#include <gtest/gtest.h>

#include "drive.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "track.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

TEST(Track, KnowsTheLeapSeconds) {
  EXPECT_EQ(leapSeconds(1317340800), 15);  // 2011-09-30
  EXPECT_EQ(leapSeconds(1483228799), 17);
  EXPECT_EQ(leapSeconds(1483228800), 18);  // 2017-01-01
  EXPECT_EQ(leapSeconds(kDriveStart), 18);
}
TEST(Track, FindsTheWeekOfWeekSeconds) {
  // 2020-09-13 12:26:40 UTC was a Sunday.
  EXPECT_NEAR(gpsWeekSeconds(kDriveStart), 12 * 3600 + 26 * 60 + 40 + 18, 1e-6);
  for (const Clock clock : {Clock::GpsWeek, Clock::UtcWeek}) {
    Track t;
    t.clock = clock;
    t.points.resize(2);
    t.points[0].time = 604790, t.points[1].time = 5;  // across midnight from Saturday to Sunday
    useUnixTime(t, kDriveStart - 40000);
    EXPECT_NEAR(t.points[1].time - t.points[0].time, 15, 1e-6);
    EXPECT_NEAR(t.points[1].time, kDriveStart - 44800 + 5 - (clock == Clock::GpsWeek ? 18 : 0), 1e-6);
  }
}
TEST(Track, ConvertsHeadingsBetweenTrueAndGridNorth) {
  // Along a meridian, 2 degrees east of the middle of its zone: the grid is turned by about 2 * sin(latitude) degrees.
  Track t;
  t.frame = Track::Places, t.attitude = true;
  t.points.resize(2);
  for (int i = 0; i < 2; ++i) t.points[i].position = {48 + 0.01 * i, 11, 500}, t.points[i].rollPitchYaw = {0.1, 0.2, M_PI / 2};
  const Track grid = inGrid(t, kDriveSystem);
  const Vector3d north = grid.points[1].position - grid.points[0].position;
  EXPECT_NEAR(grid.points[0].rollPitchYaw.z(), std::atan2(north.y(), north.x()), 1e-5);
  EXPECT_NEAR(grid.points[0].rollPitchYaw.z() - M_PI / 2, 2 * M_PI / 180 * std::sin(48 * M_PI / 180), 1e-4);
  const Track back = asPlaces(grid);
  EXPECT_LT((back.points[1].position - t.points[1].position).norm(), 1e-9);
  EXPECT_LT((back.points[1].rollPitchYaw - t.points[1].rollPitchYaw).norm(), 1e-8);
  EXPECT_THROW(asPlaces(Track{}), std::runtime_error);
}
TEST(Track, InterpolatesOnASmoothCurve) {
  const Track t = driveTrack(1);
  double worst = 0, turned = 0;
  for (double s = 0.5; s < 299; s += 1.7) {
    const auto p = trackAt(t.points, kDriveStart + s, 2);
    ASSERT_TRUE(p);
    worst = std::max(worst, (p->position - kDriveOrigin - driveAt(s).position).norm());
    turned = std::max(turned, std::abs(p->rollPitchYaw.z() - driveAt(s).rollPitchYaw.z()));
  }
  EXPECT_LT(worst, 0.003);  // a straight line between them would be 0.04 m off
  EXPECT_LT(turned, 0.002);
  EXPECT_FALSE(trackAt(t.points, kDriveStart + 0.5, 0.9));  // a gap
  EXPECT_FALSE(trackAt(t.points, kDriveStart + 1000, 2));
}
TEST(Track, DoesNotSwingOutAfterAStop) {
  std::vector<TrackPoint> p(4);
  for (int i = 0; i < 4; ++i) p[std::size_t(i)].position = {double(i), 0, 0};
  p[0].time = 0, p[1].time = 1, p[2].time = 61, p[3].time = 62;  // a minute's stop between 1 and 2
  for (double t = 0; t <= 62; t += 0.1) {
    const double x = trackAt(p, t, 100)->position.x();
    EXPECT_GE(x, -1e-9);
    EXPECT_LE(x, 3 + 1e-9);
    if (t > 1 && t < 61) {
      EXPECT_GT(x, 0.95);
      EXPECT_LT(x, 2.05);
    }
  }
}

namespace {
// The drive with a scan every 0.2 s, of which every fifth is a keyframe.
Map withScans() {
  Map map = driveMap();
  for (int i = 1; i <= int(kDriveSeconds) * 5; ++i) {
    const auto before = std::uint32_t((i - 1) / 5);
    const auto at = driveAt(i * 0.2);
    map.scans.push_back({at.timeNs, before, map.trajectory[before].transform().inverse() * at.transform()});
  }
  return map;
}
}  // namespace

TEST(Track, HasEveryScanOfAMap) {
  const Map map = withScans();
  const Track t = trackOf(map, {Sampling::EveryScan, 0});
  ASSERT_EQ(t.points.size(), 1501u);
  EXPECT_EQ(t.epsg, kDriveSystem);
  for (int i = 0; i <= 1500; ++i) {
    const auto at = driveAt(i * 0.2);
    ASSERT_NEAR(t.points[std::size_t(i)].time, at.time, 1e-6);
    ASSERT_LT((t.points[std::size_t(i)].position - at.position - kDriveOrigin).norm(), 1e-6);
    ASSERT_LT((t.points[std::size_t(i)].rollPitchYaw - at.rollPitchYaw).norm(), 1e-6);
  }
  EXPECT_EQ(trackOf(map).points.size(), 301u);
}
TEST(Track, ScansFollowAnEditWithoutSteps) {
  const Map map = withScans(), moved = moveStretch(map, {100, 100}, {{0, 0, 3}, {0, 0, 0}}, 5);
  const auto before = trackOf(map, {Sampling::EveryScan, 0}).points, after = trackOf(moved, {Sampling::EveryScan, 0}).points;
  ASSERT_EQ(before.size(), after.size());
  EXPECT_NEAR(after[500].position.z() - before[500].position.z(), 3, 1e-9);
  for (std::size_t i = 1; i < after.size(); ++i) {
    const double now = after[i].position.z() - before[i].position.z(),
                 last = after[i - 1].position.z() - before[i - 1].position.z();
    EXPECT_LT(std::abs(now - last), 0.75) << i;  // 3 m over one keyframe, in 5 steps
  }
}
TEST(Track, DeletingAStretchLeavesAHole) {
  const Map map = deleteStretch(withScans(), {100, 119});
  EXPECT_EQ(map.scans.size(), 1500u - 21 * 5);
  for (const auto& p : trackOf(map, {Sampling::EveryScan, 0}).points) {
    const double s = p.time - kDriveStart;
    EXPECT_TRUE(s <= 99 + 1e-6 || s >= 120 - 1e-6) << s;
    EXPECT_LT((p.position - kDriveOrigin - driveAt(s).position).norm(), 3e-6) << s;  // `time` is good to 0.24 us
  }
  const Track fixed = trackOf(map, {Sampling::FixedRate, 10});
  EXPECT_EQ(fixed.points.size(), 3001u - 209);  // not bridged
}
TEST(Track, GivesAFixedRate) {
  const Track t = trackOf(withScans(), {Sampling::FixedRate, 50});
  ASSERT_EQ(t.points.size(), 15001u);
  double worst = 0;
  for (std::size_t i = 0; i < t.points.size(); ++i) {
    ASSERT_NEAR(t.points[i].time - kDriveStart, 0.02 * double(i), 1e-6);
    worst = std::max(worst, (t.points[i].position - kDriveOrigin - driveAt(0.02 * double(i)).position).norm());
  }
  EXPECT_LT(worst, 0.001);
  EXPECT_THROW(trackOf(withScans(), {Sampling::FixedRate, 0}), std::runtime_error);
}
TEST(Track, BecomesAReferenceInTheMapsCoordinates) {
  const Map map = driveMap();
  Track t = asPlaces(driveTrack());
  t.clock = Clock::GpsWeek;
  for (auto& p : t.points) p.time = gpsWeekSeconds(p.time);
  const Reference r = referenceFor(map, t);
  EXPECT_TRUE(r.placed);
  EXPECT_TRUE(r.attitude);
  const auto at = trackAt(r.points, map.trajectory[77].time, 1);
  ASSERT_TRUE(at);
  EXPECT_LT((at->position - map.trajectory[77].position).norm(), 1e-3);
  EXPECT_LT((at->rollPitchYaw - map.trajectory[77].rollPitchYaw).norm(), 1e-4);
  EXPECT_FALSE(referenceFor(driveMap(0, false), t).placed);
  for (auto& p : t.points) p.time += 5000;
  try {
    referenceFor(map, t);
    FAIL();
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("4698 s later"), std::string::npos) << e.what();
  }
  EXPECT_TRUE(referenceFor(map, t, {-5000, 5}).placed);
}
