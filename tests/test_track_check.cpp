#include <gtest/gtest.h>
#include <gtsam/config.h>
#ifdef GTSAM_USE_TBB
#include <tbb/parallel_for.h>
#endif

#include <filesystem>
#include <fstream>
#include <atomic>
#include <chrono>
#include <random>
#include <thread>

#include "../src/big_stack.hpp"
#include "drive.hpp"
#include "georeference.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "lio_sam_offline/report.hpp"
#include "track_check.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

namespace {
double worstError(const Map& map) {
  double worst = 0;
  for (std::size_t k = 0; k < map.trajectory.size(); ++k)
    worst = std::max(worst, (map.trajectory[k].position + *map.origin - kDriveOrigin - driveAt(double(k)).position).norm());
  return worst;
}
double usualError(const Map& map) {
  std::vector<double> off;
  for (std::size_t k = 0; k < map.trajectory.size(); ++k)
    off.push_back((map.trajectory[k].position + *map.origin - kDriveOrigin - driveAt(double(k)).position).norm());
  return spreadOf(off).rmse;
}
}  // namespace

TEST(TrackCheck, MeasuresTheDifferenceToAReference) {
  Map map = driveMap();
  const Vector3d lever(0.3, -0.5, 1.2);
  // One second at about 5 m/s behind, and 0.1 m too high.
  for (auto& p : map.trajectory) p.position.z() += 0.1;
  const Track t = driveTrack(0.1, 0, lever);
  const Comparison c = compare(map, referenceFor(map, t), {lever, false});
  EXPECT_FALSE(c.fitted);
  EXPECT_EQ(c.at.size(), 301u);
  EXPECT_LT(c.horizontal.largest, 1e-3);
  EXPECT_NEAR(c.height.mean, 0.1, 1e-3);
  EXPECT_LT(c.heading.largest, 1e-3);
  const Comparison late =
      compare(map, referenceFor(map, t, {0.1, 5}), {lever, false});  // the reference lags, so the map is ahead
  EXPECT_NEAR(late.along.mean, 0.5, 0.05);
  EXPECT_LT(late.across.largest, 0.02);
  EXPECT_GT(compare(map, referenceFor(map, t)).horizontal.median, 0.4);  // the lever arm forgotten
}
TEST(TrackCheck, FitsWhatHasNoPlace) {
  const Comparison c = compare(driveMap(0, false), referenceFor(driveMap(0, false), driveTrack()));
  EXPECT_TRUE(c.fitted);
  EXPECT_LT(c.horizontal.largest, 0.01);
  EXPECT_LT(c.heading.largest, 1e-3);
}
TEST(TrackCheck, MeasuresDrift) {
  const Comparison c = compare(driveMap(0.5), referenceFor(driveMap(), driveTrack()));
  bool seen = false;
  for (const auto& d : c.drift)
    if (d.metres == 100) {
      seen = true;
      EXPECT_NEAR(d.change.median, 0.5, 0.05);
    }
  EXPECT_TRUE(seen);
}
TEST(TrackCheck, FindsTheTimeOffset) {
  Track t = driveTrack(0.2, 0.01);
  for (auto& p : t.points) p.time += 17.35;
  const TimeOffset o = findTimeOffset(driveMap(0.05, false), t);
  EXPECT_NEAR(o.seconds, -17.35, 0.02);
  EXPECT_LT(o.after, 0.1);
  EXPECT_TRUE(o.certain);
}
TEST(TrackCheck, IsNotSureOfTheTimeOnAStraightRoad) {
  Map map = driveMap();
  Track t = driveTrack(0.2);
  for (std::size_t k = 0; k < map.trajectory.size(); ++k) map.trajectory[k].position = {5.0 * double(k), 0, 0};
  for (auto& p : t.points) p.position = kDriveOrigin + Vector3d(5 * (p.time - kDriveStart), 0, 0);
  EXPECT_FALSE(findTimeOffset(map, t).certain);
}
TEST(TrackCheck, WritesTheDifferences) {
  const auto path = (std::filesystem::temp_directory_path() / "lio-sam-differences.csv").string();
  const Map map = driveMap();
  writeDifferences(map, compare(map, referenceFor(map, driveTrack())), path);
  std::ifstream in(path);
  std::string line;
  std::getline(in, line);
  EXPECT_EQ(line, "time,distance,dx,dy,dz,horizontal,along,across,heading_deg");
  int lines = 0;
  while (std::getline(in, line)) ++lines;
  EXPECT_EQ(lines, 301);
  in.close();
  std::filesystem::remove(path);
}

TEST(TrackCorrect, PullsADriftingPathIn) {
  const Vector3d lever(0.3, -0.5, 1.2);
  Track t = driveTrack(0.2, 0.02, lever);
  for (auto& p : t.points) p.sigma = Vector3d::Constant(0.02);
  const Map map = driveMap(0.5);
  EXPECT_GT(worstError(map), 5);
  const Corrected c = correct(map, t, {lever, 0, 0, 0});
  EXPECT_FALSE(c.placed);
  EXPECT_LT(usualError(c.map), 0.035);  // the reference itself: 0.02 in each of three directions
  EXPECT_LT(worstError(c.map), 0.08);
  EXPECT_EQ(c.used, 301u);
  EXPECT_NEAR(c.sigma, 0.02, 1e-9);
  EXPECT_GT(c.largestMove, 5);
  // Its points moved with it.
  const Vector3d seen = c.map.trajectory[200].transform() * Vector3d(0, 2, 0);
  EXPECT_LT(((*c.map.cloud)[200].getVector3fMap().cast<double>() - seen).norm(), 1e-2);
  ASSERT_EQ(c.map.accuracy.size(), 301u);
  EXPECT_GT(c.map.accuracy[150].position.x(), 0.002);
  EXPECT_LT(c.map.accuracy[150].position.x(), 0.03);
}
TEST(TrackCorrect, PlacesAMapFirst) {
  Track t = asPlaces(driveTrack(0.2, 0.01));
  const Corrected c = correct(driveMap(0.05, false), t, {Vector3d::Zero(), 0, 0.02, kDriveSystem});
  EXPECT_TRUE(c.placed);
  EXPECT_EQ(c.map.epsg, kDriveSystem);
  EXPECT_LT(worstError(c.map), 0.06);
}
TEST(TrackCorrect, LeavesOutWrongFixes) {
  Track t = driveTrack(0.2, 0.01);
  for (auto& p : t.points) {
    p.sigma = Vector3d::Constant(0.02);
    const double s = p.time - kDriveStart;
    if (s > 100 && s < 115) p.position += Vector3d(2, -1, 3);  // the receiver took reflections for a good fix
  }
  const Corrected c = correct(driveMap(0.3), t);
  EXPECT_NEAR(double(c.rejected), 14, 2);
  EXPECT_LT(worstError(c.map), 0.3);
}
TEST(TrackCorrect, KeepsTheShapeWhereThereIsNoReference) {
  Track t = driveTrack(0.2, 0.01);
  t.points.erase(std::remove_if(t.points.begin(), t.points.end(),
                                [](const auto& p) { return p.time > kDriveStart + 100 && p.time < kDriveStart + 160; }),
                 t.points.end());
  for (auto& p : t.points) p.sigma = Vector3d::Constant(0.02);
  const Corrected c = correct(driveMap(0.3), t);
  EXPECT_LT(worstError(c.map), 0.35);  // over 300 m without; the drift alone is 0.9 m there
  // Least certain in the middle of the gap, best near its ends.
  EXPECT_GT(c.map.accuracy[130].position.x(), 2 * c.map.accuracy[60].position.x());
}
TEST(TrackCorrect, DoesNotTrustAPoorReferenceMoreThanItself) {
  // Metres of error that hardly changes from one second to the next, as without corrections: no averaging it away.
  Track t = driveTrack(1);
  for (auto& p : t.points) p.quality = 5;
  const Corrected c = correct(driveMap(), t);
  EXPECT_GT(c.map.accuracy[150].position.x(), 0.3);
  EXPECT_LT(c.map.accuracy[150].position.x(), 2);
}
TEST(TrackCorrect, LaterAdjustmentsKeepIt) {
  Map map = driveMap(0.5);
  Track t = driveTrack(0.2);
  for (auto& p : t.points) p.sigma = Vector3d::Constant(0.02);
  for (int k : {20, 280}) {  // two control points, seen exactly
    Landmark l;
    l.name = "P" + std::to_string(k), l.hasHeight = true;
    l.surveyed = driveAt(k).transform() * Vector3d(0, 2, 0) + kDriveOrigin;
    l.seen.push_back({std::uint32_t(k), Vector3d(0, 2, 0)});
    map.landmarks.push_back(l);
  }
  const Corrected c = correct(map, t);
  EXPECT_LT(worstError(c.map), 0.05);
  EXPECT_LT(worstError(adjust(c.map).map), 0.05);
}
namespace {
// Control points seen exactly, at these seconds of the drive.
void mark(Map& map, std::initializer_list<int> seconds, bool check = false) {
  for (const int k : seconds) {
    Landmark l;
    l.name = "P" + std::to_string(k), l.check = check;
    l.surveyed = driveAt(k).transform() * Vector3d(0, 2, 0) + kDriveOrigin;
    l.seen.push_back({std::uint32_t(k), Vector3d(0, 2, 0)});
    map.landmarks.push_back(l);
  }
}
Track accurate(double interval = 0.2, double noise = 0.01, double sigma = 0.02) {
  Track t = driveTrack(interval, noise);
  for (auto& p : t.points) p.sigma = Vector3d::Constant(sigma);
  return t;
}
bool has(const std::string& in, const std::string& text) { return in.find(text) != std::string::npos; }
struct Saved {
  std::string path =
      (std::filesystem::temp_directory_path() / ("lio-sam-history-" + std::to_string(std::random_device{}()))).string();
  ~Saved() { std::filesystem::remove_all(path); }
};
}  // namespace

TEST(TrackCorrect, PointsThatShapedThePathStayDependent) {
  Map map = driveMap(0.5);
  mark(map, {20, 80, 150, 220, 280});
  Map c = correct(map, accurate(0.2, 0.01, 0.5)).map;
  c.landmarks[1].check = c.landmarks[3].check = true;
  // Adjusting again starts from the path that they have bent already.
  const Map again = adjust(c).map;
  const Saved saved;
  saveMap(again, saved.path);
  for (const Map& m : {c, again, openMap(saved.path)}) {
    const std::string html = surveyReport(m, {});
    EXPECT_TRUE(has(html, "Not independent") && has(html, "P80, P220"));
    EXPECT_FALSE(has(html, "(independent)") || has(html, "ASPRS Positional") || has(html, "95% confidence"));
  }
  // The same for an edit after Adjust, even if the coordinates were changed in between.
  Map edited = adjust(map).map;
  edited.landmarks[1].used = false;
  edited = moveStretch(edited, {100, 110}, {{0, 0, 0.1}, Vector3d::Zero()}, 5);
  edited.landmarks[1].check = true;
  EXPECT_TRUE(has(surveyReport(adjust(edited).map, {}), "Not independent"));
  // But not if Adjust can start from the path before.
  Map clean = adjust(map).map;
  clean.landmarks[1].check = true;
  EXPECT_TRUE(has(surveyReport(clean, {}), "Not independent"));
  EXPECT_FALSE(has(surveyReport(adjust(clean).map, {}), "Not independent"));
}
TEST(TrackCorrect, ReportRemembersTheReference) {
  Map map = driveMap(0.5);
  const Map corrected = correct(map, accurate()).map;
  const Map edited = moveStretch(corrected, {100, 110}, {{0, 0, 0.1}, Vector3d::Zero()}, 5);
  EXPECT_TRUE(edited.accuracy.empty());
  const Saved saved;
  saveMap(edited, saved.path);
  for (const Map& m : {edited, openMap(saved.path)}) {
    const std::string html = surveyReport(m, {});
    EXPECT_TRUE(has(html, "corrected to a reference trajectory") && has(html, "Those of the reference trajectory"));
    EXPECT_FALSE(has(html, "GPS in the recording") || has(html, "WGS 84 ellipsoid"));
  }
  Map with = corrected;
  mark(with, {20, 280});
  EXPECT_TRUE(has(surveyReport(adjust(with).map, {}), "corrected to a reference trajectory, then adjusted to landmarks"));
  // Plain GPS does not replace control points.
  Map placed = driveMap(0.5);
  mark(placed, {20, 280});
  EXPECT_THROW(georeference(correct(placed, accurate()).map, fixesOf(accurate())), std::runtime_error);
}
TEST(PathHistory, PointsThatPlacedTheMapStayDependent) {
  Map map = driveMap(0.5);
  mark(map, {20, 80, 150, 280});
  Landmark tie;
  tie.name = "T1";
  for (const std::uint32_t k : {40u, 42u}) {
    const Vector3d corner = map.trajectory[40].transform() * Vector3d(0, 2, 0);
    tie.seen.push_back({k, map.trajectory[k].transform().inverse() * corner});
  }
  map.landmarks.push_back(tie);
  const Saved saved, again;
  saveMap(adjust(map).map, saved.path);
  Map m = openMap(saved.path);
  for (auto& l : m.landmarks) l.check = l.name != "T1";
  EXPECT_TRUE(has(surveyReport(m, {}), "Adjust used P20, P80, P150, P280 before"));
  EXPECT_TRUE(has(surveyReport(m, {}), "to at least two other control points"));
  // The tie alone can be adjusted to, but it does not say where the map is. So that still comes from the others.
  m = adjust(m).map;
  saveMap(m, again.path);
  for (const Map& now : {m, openMap(again.path)}) {
    const std::string html = surveyReport(now, {});
    EXPECT_TRUE(has(html, "shifted and turned onto P20, P80, P150, P280"));
    EXPECT_TRUE(has(html, "4 control points") && has(html, "Those of the control points"));
    EXPECT_FALSE(has(html, "(independent)") || has(html, "95% confidence") || has(html, "GPS in the") || has(html, "WGS 84 ell"));
  }
  // Placed onto others, they are a fair test.
  for (auto& l : m.landmarks) l.check = l.name == "P80" || l.name == "P150";
  m = adjust(m).map;
  EXPECT_TRUE(has(surveyReport(m, {}), "(independent)") && has(surveyReport(m, {}), "2 control points"));
}
TEST(PathHistory, OnlyPointsThatPlacedTheMapAreSaidTo) {
  Map map = driveMap(0.5);
  mark(map, {20, 150});
  EXPECT_TRUE(has(surveyReport(map, {}), "GPS in the recording"));  // not adjusted to them
  EXPECT_TRUE(has(surveyReport(map, {}), "WGS 84 ellipsoid"));
  map.landmarks.pop_back();
  auto& only = map.landmarks[0];  // seen twice, so it ties the path to itself
  only.seen.push_back({21, map.trajectory[21].transform().inverse() * (map.trajectory[20].transform() * Vector3d(0, 2, 0))});
  const Map tied = adjust(map).map;
  EXPECT_TRUE(tied.landmarks[0].used);
  EXPECT_TRUE(has(surveyReport(tied, {}), "GPS in the recording") && has(surveyReport(tied, {}), "WGS 84 ellipsoid"));
  Map later = correct(driveMap(0.5), accurate()).map;
  mark(later, {20, 280});
  EXPECT_FALSE(has(surveyReport(later, {}), "Those of the control points"));
  // Heights that no control point had stay as they were.
  Map flat = driveMap(0.5);
  mark(flat, {20, 280});
  for (auto& l : flat.landmarks) l.hasHeight = false;
  EXPECT_TRUE(has(surveyReport(adjust(flat).map, {}), "no control point had one"));
  // GPS afterwards, with the control points as check points: then it is GPS that places the map.
  for (auto& l : flat.landmarks) l.check = true;
  const Map gps = georeference(flat, fixesOf(accurate())).map;
  EXPECT_TRUE(has(surveyReport(gps, {}), "GPS in the recording"));
}
TEST(PathHistory, FittedPointsAreNoTestAfterAnEditEither) {
  Map map = driveMap(0.5);
  mark(map, {20, 150, 280});
  const Map adjusted = adjust(map).map;
  const Map edited = moveStretch(adjusted, {100, 110}, {{0, 0, 0.1}, Vector3d::Zero()}, 5);
  for (const Map& m : {adjusted, edited, correct(map, accurate()).map})
    EXPECT_TRUE(has(surveyReport(m, {}), "No independent check points"));
  EXPECT_TRUE(has(surveyReport(edited, {}), "adjusted to landmarks and edited"));
  EXPECT_TRUE(has(surveyReport(edited, {}), "had already bent the path"));
  EXPECT_FALSE(has(surveyReport(map, {}), "No independent check points"));  // nothing was fitted
}
TEST(PathHistory, AnotherNameDoesNotMakeAPointIndependent) {
  Map map = driveMap(0.5);
  mark(map, {20, 80, 150, 280});
  const Saved saved;
  saveMap(correct(map, accurate()).map, saved.path);
  Map m = openMap(saved.path);
  m.landmarks[1].check = m.landmarks[2].check = true, m.landmarks[2].used = false;
  m.landmarks[2].name = "New";
  EXPECT_TRUE(has(surveyReport(m, {}), "Not independent: P80, New helped"));
}
TEST(PathHistory, OfOlderMaps) {
  Map map = driveMap(0.5);
  mark(map, {20, 150, 280});
  const Saved saved;
  saveMap(adjust(map).map, saved.path);
  std::filesystem::remove(saved.path + "/history.csv");
  EXPECT_TRUE(has(surveyReport(openMap(saved.path), {}), "3 control points"));
}
TEST(Report, FindsABlunderAmongFewCheckPoints) {
  Map map = driveMap();
  mark(map, {20, 50, 80, 110, 140, 170, 200, 230}, true);
  EXPECT_TRUE(has(surveyReport(map, {}), "ASPRS Positional"));
  for (std::size_t i = 0; i < 8; ++i) map.landmarks[i].surveyed->x() += 0.02 * std::sin(double(i));
  EXPECT_FALSE(has(surveyReport(map, {}), "Off by more"));
  map.landmarks[3].surveyed->x() += 5;
  EXPECT_TRUE(has(surveyReport(map, {}), "other check points: P110."));
  EXPECT_FALSE(has(surveyReport(map, {}), "ASPRS Positional"));
}
TEST(TrackCorrect, TurnsTheLeverBetweenKeyframes) {
  // Straight on while turning by 23 degrees per keyframe, with the positions halfway.
  std::vector<TrajectoryPoint> path;
  Track t;
  t.frame = Track::Grid, t.epsg = kDriveSystem;
  const Vector3d lever(1.5, 0.7, 2);
  for (int k = 0; k < 200; ++k) {
    const auto at = [&](double s) {
      return TrajectoryPoint{kDriveStart + s, {s, 0.3 * s, 0}, {0, 0, std::remainder(0.4 * s, 2 * M_PI)}};
    };
    path.push_back(at(k));
    const auto half = at(k + 0.5);
    TrackPoint p;
    p.time = half.time, p.position = half.transform() * lever + kDriveOrigin, p.sigma = Vector3d::Constant(0.01);
    t.points.push_back(p);
  }
  Map map = makeMap(path, {{0, 2, 0}}, {{1, 0, 0}});
  map.origin = kDriveOrigin, map.epsg = kDriveSystem;
  CorrectOptions options;
  options.lever = lever;
  const Map c = correct(map, t, options).map;
  double worst = 0;
  for (std::size_t k = 0; k < path.size(); ++k) worst = std::max(worst, (c.trajectory[k].position - path[k].position).norm());
  EXPECT_LT(worst, 0.002);
}
TEST(TrackCorrect, OneControlPointCountsToo) {
  Map map = driveMap();
  mark(map, {150});
  Track t = accurate(0.2, 0, 0.5);
  for (auto& p : t.points) p.position.z() += 0.4;
  const Map m = correct(map, t).map;
  EXPECT_LT(surveyOffset(m, m.landmarks[0])->norm(), 0.1);
  EXPECT_TRUE(has(surveyReport(m, {}), "1 control point and a reference trajectory"));
}
#ifdef GTSAM_USE_TBB
TEST(BigStack, KeepsTheWorkInItsThread) {
  // GTSAM shares its work with TBB's threads, whose small stacks overflow. That depends on which of them is free, so a long
  // recording does not always show it.
  std::atomic<int> elsewhere{0};
  withBigStack([&] {
    const auto here = std::this_thread::get_id();
    tbb::parallel_for(0, 200, [&](int) {
      if (std::this_thread::get_id() != here) ++elsewhere;
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    });
  });
  EXPECT_EQ(elsewhere, 0);
  EXPECT_THROW(withBigStack([] { throw std::runtime_error("passed on"); }), std::runtime_error);
}
#endif
TEST(TrackCorrect, LongRecordings) {
  // Recursion as deep as the path is long needs more stack than programs get.
  std::vector<TrajectoryPoint> path;
  Track t;
  t.frame = Track::Grid, t.epsg = kDriveSystem;
  for (int k = 0; k < 6000; ++k) {
    path.push_back({kDriveStart + k, {double(k), 50 * std::sin(k * 0.01), 0}, {0, 0, 0.1}});
    TrackPoint p;
    p.time = path.back().time, p.position = path.back().position + kDriveOrigin, p.sigma = Vector3d::Constant(0.02);
    t.points.push_back(p);
    path.back().position.y() += 0.0005 * k;
  }
  Map map = makeMap(path, {{0, 2, 0}}, {{1, 0, 0}});
  map.origin = kDriveOrigin, map.epsg = kDriveSystem;
  const Map c = correct(map, t).map;
  EXPECT_NEAR(c.trajectory[5000].position.y(), 50 * std::sin(50.0), 0.05);
}
TEST(TrackCorrect, SparseReferences) {
  for (const bool placed : {true, false}) {
    const Corrected c = correct(driveMap(0.1, placed), accurate(10, 0.01));
    double worst = 0;
    std::size_t beyond = 0;
    for (std::size_t k = 0; k < c.map.trajectory.size(); ++k) {
      const Vector3d off = c.map.trajectory[k].position + *c.map.origin - driveAt(double(k)).position - kDriveOrigin;
      worst = std::max(worst, off.norm());
      beyond += off.norm() > 3 * c.map.accuracy[k].position.norm();
    }
    EXPECT_LT(worst, 0.25) << placed;
    EXPECT_LT(beyond, 10u) << placed;
  }
}
TEST(TrackCorrect, PositionsBetweenKeyframes) {
  // They have to be carried to the keyframe, in a map that has turned by up to 9 degrees.
  Map map = driveMap();
  const auto was = map.trajectory;
  for (std::size_t k = 1; k < was.size(); ++k) {
    const double turn = 0.0005 * double(k);
    map.trajectory[k].position =
        map.trajectory[k - 1].position + Eigen::AngleAxisd(turn, Vector3d::UnitZ()) * (was[k].position - was[k - 1].position);
    map.trajectory[k].rollPitchYaw.z() += turn;
  }
  for (const double interval : {1.0, 3.0}) {
    Track t;
    t.frame = Track::Grid, t.epsg = kDriveSystem;
    for (double s = 0.4; s < kDriveSeconds; s += interval) {
      TrackPoint p;
      p.time = kDriveStart + s, p.position = driveAt(s).position + kDriveOrigin, p.sigma = Vector3d::Constant(0.02);
      t.points.push_back(p);
    }
    const Corrected c = correct(map, t);
    EXPECT_EQ(c.rejected, 0u) << interval;
    EXPECT_LT(worstError(c.map), 0.015 + 0.025 * interval) << interval;
  }
}
TEST(TrackCorrect, NoiseWithinTheStatedAccuracy) {
  // Independent from one position to the next, instead of wandering. Of such errors 3% are beyond the limit of three sigmas.
  for (const double noise : {0.02, 0.05, 0.1}) {
    const Corrected c = correct(driveMap(0.3), accurate(1, noise, noise));
    EXPECT_LT(c.rejected, 15u) << noise;
    EXPECT_LT(usualError(c.map), 1.8 * noise) << noise;  // the reference itself is usually off by 1.54 times that, in 3D
  }
}
TEST(TrackCorrect, SaysWhereItLeftPositionsOut) {
  Track t = accurate();
  for (auto& p : t.points)
    if (const double s = p.time - kDriveStart; s > 100 && s < 115) p.position += Vector3d(2, -1, 3);
  const Corrected c = correct(driveMap(0.3), t);
  ASSERT_EQ(c.leftOut.size(), 1u);
  EXPECT_NEAR(double(c.leftOut[0].first), 101, 2);
  EXPECT_NEAR(double(c.leftOut[0].second), 114, 2);
}
TEST(TrackCorrect, HeightsWithoutControlAreUnknown) {
  Map map = driveMap(0.5);
  mark(map, {20, 150, 280});
  EXPECT_GT(adjust(map).map.accuracy[150].position.z(), 0);
  for (auto& l : map.landmarks) l.hasHeight = false;
  const Map m = adjust(map).map;
  EXPECT_GT(m.accuracy[150].position.x(), 0);
  EXPECT_EQ(m.accuracy[150].position.z(), 0);  // not known, rather than millimetres
  const std::string html = surveyReport(m, {});
  EXPECT_TRUE(has(html, "Estimated accuracy"));
  EXPECT_FALSE(has(html, "± height"));
}
TEST(TrackCheck, LapsDoNotTellTheTimeOffset) {
  // Round and round, the shape is the same one lap later.
  std::vector<TrajectoryPoint> path;
  Track t;
  t.frame = Track::Grid, t.epsg = kDriveSystem;
  std::mt19937 random(3);
  std::normal_distribution<double> error(0, 0.03);
  for (int i = -500; i < 3500; ++i) {
    const double s = i * 0.1, a = s * 2 * M_PI / 30;
    TrackPoint p;
    p.time = kDriveStart + s, p.position = Vector3d(30 * std::cos(a), 20 * std::sin(a), 0) + kDriveOrigin;
    if (i >= 0 && i < 3000 && i % 10 == 0)
      path.push_back({p.time + 3, p.position - kDriveOrigin + Vector3d(error(random), error(random), error(random)), {0, 0, a}});
    t.points.push_back(p);
  }
  Map map = makeMap(path, {{0, 2, 0}}, {{1, 0, 0}});
  map.origin = kDriveOrigin, map.epsg = kDriveSystem;
  EXPECT_FALSE(findTimeOffset(map, t).certain);
}
TEST(PathCheck, FindsAPositionThatSticksOut) {
  Map map = driveMap();
  map.trajectory[150].position.z() += 20;
  ASSERT_FALSE(checkPath(map).empty());
  EXPECT_EQ(checkPath(map)[0].last, 150u);
}
TEST(TrackCorrect, SaysWhyItCannot) {
  Track local = driveTrack();
  local.frame = Track::Local;
  EXPECT_THROW(correct(driveMap(), local), std::runtime_error);
  Track late = driveTrack();
  for (auto& p : late.points) p.time += 1e6;
  EXPECT_THROW(correct(driveMap(), late), std::runtime_error);
}

TEST(PathCheck, FindsJumpsAndHoles) {
  EXPECT_TRUE(checkPath(driveMap()).empty());
  Map map = driveMap();
  for (std::size_t k = 150; k < map.trajectory.size(); ++k) map.trajectory[k].position.y() += 25;
  const auto found = checkPath(map);
  ASSERT_EQ(found.size(), 1u);
  EXPECT_EQ(found[0].last, 150u);
  EXPECT_NE(found[0].text.find("jumps"), std::string::npos);
}

TEST(TrackCheck, ReportShowsTheComparisonAndTheAccuracy) {
  Map map = driveMap(0.5);
  const Track t = driveTrack(0.1, 0.02);
  const auto has = [](const std::string& in, const char* text) { return in.find(text) != std::string::npos; };
  ReportDetails details;
  details.comparison = compare(map, referenceFor(map, t));
  details.reference = "flight <1>.sbet";
  const std::string before = surveyReport(map, details);
  EXPECT_TRUE(has(before, "Compared with flight &lt;1&gt;.sbet") && has(before, "Heading (°)") && has(before, "Drift over (m)"));
  EXPECT_FALSE(has(before, "Estimated accuracy") || has(before, "nan") || has(before, "inf"));
  CorrectOptions o;
  o.sigma = 0.02;
  map = correct(map, t, o).map;
  map.units = Units::UsSurveyFeet;
  details.comparison = compare(map, referenceFor(map, t));
  const std::string after = surveyReport(map, details);
  EXPECT_TRUE(has(after, "Estimated accuracy") && has(after, "Drift over (US ft)"));
  EXPECT_TRUE(has(after, "then corrected to a reference trajectory") && has(after, "Those of the reference trajectory"));
  EXPECT_FALSE(has(after, "nan") || has(after, "inf"));
  EXPECT_NE(before, after);
}
TEST(TrackCheck, PlacingWithGpsForgetsTheAccuracyOfTheCorrection) {
  CorrectOptions o;
  o.sigma = 0.02;
  const Map corrected = correct(driveMap(0.5), driveTrack(0.1, 0.02), o).map;
  ASSERT_FALSE(corrected.accuracy.empty());
  const Map placed = georeference(corrected, fixesOf(driveTrack(1, 1)), 0, Vector3d::Zero()).map;
  EXPECT_TRUE(placed.accuracy.empty());
}
