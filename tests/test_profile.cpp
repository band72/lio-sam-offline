#include <gtest/gtest.h>

#include <algorithm>
#include <set>

#include "lio_sam_offline/adjustment.hpp"
#include "map_maker.hpp"
#include "profile.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

namespace {

// 101 keyframes, 1 m apart along x, at survey height 50. Point k is keyframe k's corner, 2 m to the left.
Map level() {
  std::vector<TrajectoryPoint> path;
  for (int i = 0; i <= 100; ++i) path.push_back({double(i), {double(i), 0, 0}, {0.02, -0.03, 0}});
  Map m = makeMap(path, {{0, 2, 0}}, {{1, 0, 0}});
  m.origin = Vector3d(1000, 2000, 50);
  return m;
}
Landmark seenAt(const Map& m, const char* name, std::size_t k, double off) {
  Landmark l;
  l.name = name;
  l.seen = {sightingOf(m, k)};
  l.surveyed = positionOf(m, l.seen[0]) + *m.origin + Vector3d(0, 0, off);
  return l;
}

}  // namespace

TEST(Profile, AGripMovesOnlyBetweenItsNeighbours) {
  const Map m = level();
  const auto rise = riseOf(m.trajectory, {0, 40, 60, 100}, 40, 0.1);
  ASSERT_EQ(rise.size(), 101u);
  EXPECT_DOUBLE_EQ(rise[40], 0.1);
  EXPECT_EQ(rise[0], 0);
  EXPECT_NEAR(rise[20], 0.05, 1e-12);
  EXPECT_NEAR(rise[50], 0.05, 1e-12);
  for (std::size_t k = 60; k <= 100; ++k) EXPECT_EQ(rise[k], 0);
  for (std::size_t k = 1; k <= 40; ++k) EXPECT_GE(rise[k], rise[k - 1]);
}
TEST(Profile, AllGripsTogetherRaiseItEvenly) {
  const Map m = level();
  const std::vector<std::size_t> grips{10, 35, 90};  // none at the ends: those follow the grip next to them
  std::vector<double> sum(101, 0);
  for (const auto g : grips) {
    const auto rise = riseOf(m.trajectory, grips, g, -0.2);
    for (std::size_t k = 0; k < sum.size(); ++k) sum[k] += rise[k];
  }
  for (const double s : sum) EXPECT_NEAR(s, -0.2, 1e-12);
}
TEST(Profile, WorksWhereTheScannerStoodStill) {
  std::vector<TrajectoryPoint> path(9, {0, {1, 1, 1}, {0, 0, 0}});
  for (const double r : riseOf(path, {0, 4, 8}, 4, 1)) EXPECT_TRUE(r >= 0 && r <= 1);
  EXPECT_EQ(riseOf(path, {0, 4, 8}, 4, 1)[4], 1);
  EXPECT_THROW(riseOf(path, {0, 8}, 4, 1), std::runtime_error);  // not a grip
}
TEST(Profile, RaisingChangesHeightsOnlyAndTakesThePointsAlong) {
  Map m = level();
  m.unadjusted = m.trajectory;
  const auto rise = riseOf(m.trajectory, {0, 40, 60, 100}, 40, 0.1);
  const Map out = raiseHeights(m, rise);
  for (std::size_t k = 0; k <= 100; ++k) {
    EXPECT_LT((out.trajectory[k].position - m.trajectory[k].position - Vector3d(0, 0, rise[k])).norm(), 1e-12);
    EXPECT_EQ(out.trajectory[k].rollPitchYaw, m.trajectory[k].rollPitchYaw);
    EXPECT_NEAR(out.cloud->at(k).z - m.cloud->at(k).z, rise[k], 1e-5);
    EXPECT_NEAR(out.cloud->at(k).x, m.cloud->at(k).x, 1e-5);
  }
  EXPECT_TRUE(out.unadjusted.empty());  // a later Adjust starts from here
  EXPECT_TRUE(out.accuracy.empty());
  EXPECT_THROW(raiseHeights(m, {1, 2}), std::runtime_error);
}
TEST(Profile, SaysWhereTheSurveyWouldPutThePath) {
  Map m = level();
  m.landmarks = {seenAt(m, "A", 40, 0.03), seenAt(m, "B", 70, -0.02), seenAt(m, "C", 80, 5), seenAt(m, "D", 90, 0.5)};
  m.landmarks[1].check = true;
  m.landmarks[2].hasHeight = false;
  m.landmarks[3].vertical = false;  // surveyed, but Adjust leaves its height alone
  const auto at = controlHeights(m);
  ASSERT_EQ(at.size(), 3u);
  EXPECT_EQ(at[0].name, "A");
  EXPECT_EQ(at[0].keyframe, 40u);
  EXPECT_NEAR(at[0].height, 0.03, 1e-5);
  EXPECT_TRUE(at[0].control);
  EXPECT_FALSE(at[1].control);
  EXPECT_FALSE(at[2].control);
  // Raising the path by as much makes the point fit.
  const Map out = raiseHeights(m, riseOf(m.trajectory, {0, 40, 100}, 40, at[0].height - m.trajectory[40].position.z()));
  EXPECT_NEAR(surveyOffset(out, out.landmarks[0])->z(), 0, 1e-5);
  m.origin.reset();
  EXPECT_TRUE(controlHeights(m).empty());  // the two are not in the same coordinates
}
TEST(Profile, APointThatThePathWasSetToIsNoIndependentCheck) {
  Map m = level();
  m.landmarks = {seenAt(m, "A", 40, 0.03), seenAt(m, "B", 70, 0)};
  const auto rise = riseOf(m.trajectory, {0, 40, 100}, 40, 0.03);
  const Map free = raiseHeights(m, rise), held = raiseHeights(raiseHeights(m, rise, "A"), rise, "A");
  EXPECT_EQ(int(influenceOf(free, free.landmarks[0])), int(Influence::Edited));  // moved there, but not onto it
  EXPECT_EQ(int(influenceOf(held, held.landmarks[0])), int(Influence::ForGood));
  EXPECT_EQ(int(influenceOf(held, held.landmarks[1])), int(Influence::Edited));
  EXPECT_EQ(held.history.landmarks.size(), 1u);
}
TEST(Profile, StartsWithGripsAtTheEndsAndTheControl) {
  const Map m = level();
  const auto grips = usualGrips(m.trajectory, {33, 71});
  EXPECT_TRUE(std::is_sorted(grips.begin(), grips.end()));
  EXPECT_EQ(std::set<std::size_t>(grips.begin(), grips.end()).size(), grips.size());
  for (const std::size_t k : {0, 33, 71, 100}) EXPECT_TRUE(std::count(grips.begin(), grips.end(), k)) << k;
  EXPECT_GE(grips.size(), 8u);
  EXPECT_LE(grips.size(), 16u);
  for (std::size_t i = 1; i < grips.size(); ++i) EXPECT_LE(grips[i] - grips[i - 1], 12u);
  EXPECT_TRUE(usualGrips({}, {}).empty());
  EXPECT_EQ(usualGrips({m.trajectory[0]}, {}).size(), 1u);
}
TEST(Profile, WarnsWhenALoopComesApart) {
  Map m = level();
  m.loops = {{100, 0}, {60, 40}};
  const auto rise = riseOf(m.trajectory, {0, 40, 60, 100}, 40, 0.1);
  const auto apart = loopApart(m, rise);
  ASSERT_TRUE(apart);
  EXPECT_EQ(apart->loop.now, 60u);
  EXPECT_NEAR(apart->metres, 0.1, 1e-12);
  EXPECT_FALSE(loopApart(m, std::vector<double>(101, 0.1)));
}
