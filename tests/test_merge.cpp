#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "merge.hpp"

using namespace lio_sam_offline;

namespace {

using V = Eigen::Vector3d;

// Ground and two walls, seen from `positions` keyframes 1 m apart along x, starting at `from`, each time from `since` s.
// `turn` and `shift` put the whole map in another frame, as a second drive has its own.
Map drive(double from, int positions, double since, double turn = 0, const V& shift = V::Zero()) {
  const Eigen::Isometry3d frame = Eigen::Translation3d(shift) * Eigen::AngleAxisd(turn, V::UnitZ());
  std::mt19937 random(3);
  std::uniform_real_distribution<double> x(0, 20), y(0, 10), z(0, 3);
  std::vector<V> place;
  for (int i = 0; i < 3000; ++i) place.push_back({x(random), y(random), 0});
  for (int i = 0; i < 2000; ++i) place.push_back({x(random), 10, z(random)});
  for (int i = 0; i < 1000; ++i) place.push_back({14, y(random) * 0.4, z(random)});
  Map map;
  map.cloud.reset(new MapCloud);
  for (int k = 0; k < positions; ++k) {
    std::uint32_t n = 0;
    for (std::size_t i = std::size_t(k); i < place.size(); i += std::size_t(positions), ++n) {
      const V p = frame * place[i];
      pcl::PointXYZI q;
      q.x = float(p.x()), q.y = float(p.y()), q.z = float(p.z());
      map.cloud->push_back(q);
    }
    map.sizes.push_back({0, n});
    TrajectoryPoint t{since + k, frame * V(from + k, 5, 1)};
    t.rollPitchYaw.z() = turn, t.timeNs = std::int64_t((since + k) * 1e9);
    map.trajectory.push_back(t);
  }
  return map;
}
Landmark mark(const std::string& name, const V& at) {
  Landmark l;
  l.name = name, l.seen = {{0, at}};
  return l;
}
// The sighting that puts a landmark at `at` in a map's own frame.
Landmark markAt(const Map& map, const std::string& name, const V& at) {
  return mark(name, map.trajectory[0].transform().inverse() * at);
}

}  // namespace

TEST(Merge, FitsASecondDriveOntoTheFirstFromTwoNamedPoints) {
  Map a = drive(2, 6, 0);
  Map b = drive(8, 6, 100, 0.4, V(30, -12, 0.5));
  const Eigen::Isometry3d frame = Eigen::Translation3d(30, -12, 0.5) * Eigen::AngleAxisd(0.4, V::UnitZ());
  // Marked a little carelessly: the scans settle it.
  a.landmarks = {markAt(a, "P1", V(14, 0, 0)), markAt(a, "P2", V(2, 10, 0))};
  b.landmarks = {markAt(b, "P1", frame * V(14.2, 0.1, 0)), markAt(b, "P2", frame * V(2, 9.85, 0))};

  const auto merged = mergeMaps(a, b);
  ASSERT_EQ(merged.map.trajectory.size(), 12u);
  EXPECT_EQ(merged.map.cloud->size(), a.cloud->size() + b.cloud->size());
  EXPECT_LT((merged.map.trajectory[6].position - V(8, 5, 1)).norm(), 0.03);
  EXPECT_LT(merged.rms, 0.05);
  EXPECT_EQ(merged.map.landmarks.size(), 2u);
  std::size_t total = 0;
  for (const auto& s : merged.map.sizes) total += s.corners + s.surfaces;
  EXPECT_EQ(total, merged.map.cloud->size());
}

TEST(Merge, UsesSurveyCoordinatesWhenBothHaveThem) {
  Map a = drive(2, 6, 0), b = drive(8, 6, 100);
  a.origin = V(1000, 2000, 0), b.origin = V(1000.2, 2000.1, 0);  // B's georeferencing is 22 cm off
  const auto merged = mergeMaps(a, b);
  EXPECT_LT((merged.map.trajectory[6].position - V(8, 5, 1)).norm(), 0.03);
}

TEST(Merge, KeepsTheSurveyedCoordinatesThatOnlyTheSecondMapHas) {
  Map a = drive(2, 6, 0), b = drive(8, 6, 100);
  a.origin = b.origin = V(1000, 2000, 0);
  a.landmarks = {markAt(a, "P1", V(14, 0, 0))};
  b.landmarks = {markAt(b, "P1", V(14, 0, 0))};
  b.landmarks[0].surveyed = V(1014, 2000, 0);
  b.landmarks[0].check = true;
  b.epsg = 32617;
  const auto merged = mergeMaps(a, b);
  ASSERT_EQ(merged.map.landmarks.size(), 1u);
  ASSERT_TRUE(merged.map.landmarks[0].surveyed);
  EXPECT_TRUE(merged.map.landmarks[0].check);
  EXPECT_EQ(merged.map.landmarks[0].seen.size(), 2u);
  EXPECT_EQ(merged.map.epsg, 32617);
}

TEST(Merge, KeepsTheUnitOfTheControl) {
  Map a = drive(2, 6, 0), b = drive(8, 6, 100);
  a.origin = b.origin = V(1000, 2000, 0);
  a.units = Units::Meters;
  b.units = Units::UsSurveyFeet;
  b.landmarks = {markAt(b, "P1", V(14, 0, 0))};
  b.landmarks[0].surveyed = V(1014, 2000, 0);
  EXPECT_EQ(mergeMaps(a, b).map.units, Units::UsSurveyFeet);
  b.landmarks.clear();
  b.epsg = 2249;
  EXPECT_EQ(mergeMaps(a, b).map.units, Units::UsSurveyFeet);
}

TEST(Merge, RefusesTwoSurveysThatDisagree) {
  Map a = drive(2, 6, 0), b = drive(8, 6, 100);
  a.origin = b.origin = V(1000, 2000, 0);
  a.landmarks = {markAt(a, "P1", V(14, 0, 0))};
  b.landmarks = {markAt(b, "P1", V(14, 0, 0))};
  a.landmarks[0].surveyed = V(1014, 2000, 0);
  b.landmarks[0].surveyed = V(1014.5, 2000, 0);  // one name, two places
  EXPECT_THROW(mergeMaps(a, b), std::runtime_error);
  b.landmarks[0].surveyed = a.landmarks[0].surveyed;
  a.epsg = 32617, b.epsg = 32616;  // the same numbers in two systems are not the same place
  EXPECT_THROW(mergeMaps(a, b), std::runtime_error);
}

TEST(Merge, RefusesWhatItCannotPlaceOrThatDoesNotOverlap) {
  EXPECT_THROW(mergeMaps(drive(2, 6, 0), drive(8, 6, 100)), std::runtime_error);  // nothing says where B is
  Map a = drive(2, 6, 0), far = drive(8, 6, 100);
  a.origin = V(0, 0, 0), far.origin = V(500, 500, 0);
  EXPECT_THROW(mergeMaps(a, far), std::runtime_error);
}
