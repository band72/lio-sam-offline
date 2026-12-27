#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "drive.hpp"
#include "georeference.hpp"
#include "lio_sam_offline/adjustment.hpp"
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
