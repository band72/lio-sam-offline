#include <gtest/gtest.h>

#include <cmath>

#include "shift.hpp"

using namespace lio_sam_offline;
using Eigen::Vector3d;

namespace {
std::vector<TrajectoryPoint> line(int n) {
  std::vector<TrajectoryPoint> out;
  for (int i = 0; i < n; ++i) out.push_back({double(i), {double(i), 0, 0}, {0, 0, 0}});
  return out;
}
}  // namespace

TEST(PathShift, MeasuresEachPartOfTheMovement) {
  const auto before = line(3);
  auto after = before;
  after[1].position += Vector3d(0.3, 0.4, -1.2);
  after[2].rollPitchYaw.z() = 0.1;
  const auto s = pathShift(before, {}, after, {});
  ASSERT_TRUE(s && s->after.size() == 3 && !s->startsJoined);
  EXPECT_NEAR(s->moved(1, ShiftPart::Total), 1.3, 1e-9);
  EXPECT_NEAR(s->moved(1, ShiftPart::Horizontal), 0.5, 1e-9);
  EXPECT_NEAR(s->moved(1, ShiftPart::Height), -1.2, 1e-9);
  const auto sum = summarize(*s, ShiftPart::Height);
  EXPECT_NEAR(sum.largest, -1.2, 1e-9);  // the furthest, whichever way
  EXPECT_EQ(sum.largestAt, 1u);
  EXPECT_NEAR(sum.mean, -0.4, 1e-9);
  EXPECT_NEAR(sum.rms, 1.2 / std::sqrt(3.), 1e-9);
  EXPECT_NEAR(sum.turned, 0.1 * 180 / M_PI, 1e-9);
}

TEST(PathShift, AMovedOriginAloneIsNoMovement) {
  const auto before = line(4);
  auto after = before;
  for (auto& p : after) p.position -= Vector3d(100, 200, 0);
  const auto s = pathShift(before, Vector3d(500000, 3000000, 0), after, Vector3d(500100, 3000200, 0));
  ASSERT_TRUE(s);
  EXPECT_NEAR(summarize(*s, ShiftPart::Total).largest, 0, 1e-6);
  EXPECT_EQ(enlargementFor(*s), 1);
}

TEST(PathShift, PlacingAMapOnEarthShowsHowItTurned) {
  const auto before = line(11);
  auto after = before;  // a quarter turn, somewhere else
  for (auto& p : after) p.position = Vector3d(40, 50 + p.position.x(), 7), p.rollPitchYaw.z() = M_PI / 2;
  const auto s = pathShift(before, {}, after, Vector3d(500000, 3000000, 0));
  ASSERT_TRUE(s && s->startsJoined);
  EXPECT_NEAR(s->moved(0, ShiftPart::Total), 0, 1e-9);
  EXPECT_NEAR(s->moved(10, ShiftPart::Horizontal), 10 * std::sqrt(2.), 1e-9);
  EXPECT_NEAR(summarize(*s, ShiftPart::Total).turned, 90, 1e-9);
}

TEST(PathShift, MatchesByTimeOnceNodesWereDeleted) {
  const auto before = line(5);
  auto after = before;
  after.erase(after.begin() + 1, after.begin() + 3);
  after[1].position.y() += 0.5;  // that of second 3
  const auto s = pathShift(before, {}, after, {});
  ASSERT_TRUE(s && s->after.size() == 3);
  EXPECT_NEAR(s->moved(1, ShiftPart::Total), 0.5, 1e-9);
  EXPECT_NEAR(s->moved(2, ShiftPart::Total), 0, 1e-9);
  EXPECT_FALSE(pathShift({}, {}, after, {}));
  auto others = line(2);
  for (auto& p : others) p.time += 0.5;
  EXPECT_FALSE(pathShift(others, {}, after, {}));
}

TEST(PathShift, TurnsTheShortWayRound) {
  auto before = line(2), after = before;
  before[0].rollPitchYaw.z() = 3.1, after[0].rollPitchYaw.z() = -3.1;
  EXPECT_NEAR(pathShift(before, {}, after, {})->turned[0], (2 * M_PI - 6.2) * 180 / M_PI, 1e-9);
}

TEST(PathShift, EnlargesSmallMovementsAndEndsOnTheRealPath) {
  const auto before = line(401);
  auto after = before;
  after[200].position.y() += 0.2;
  const auto s = *pathShift(before, {}, after, {});
  const int k = enlargementFor(s);
  EXPECT_EQ(k, 100);  // 0.2 m becomes 20 of 400
  EXPECT_NEAR(drawnAt(s, 200, k, 0).y(), 0.2 - 100 * 0.2, 1e-9);
  EXPECT_NEAR(drawnAt(s, 200, k, 0.5).y(), 0.2 - 50 * 0.2, 1e-9);
  EXPECT_NEAR(drawnAt(s, 200, k, 1).y(), 0.2, 1e-9);
  after[200].position.y() += 100;
  EXPECT_EQ(enlargementFor(*pathShift(before, {}, after, {})), 1);
}

TEST(PathShift, ColoursRunFromBlueOverGreenToRed) {
  const auto at = [](double share) { return shiftColor(ShiftPart::Total, share); };
  EXPECT_TRUE(at(0).z() > at(0).x() && at(0).z() > at(0).y());
  EXPECT_TRUE(at(0.5).y() > at(0.5).x() && at(0.5).y() > at(0.5).z());
  EXPECT_TRUE(at(1).x() > at(1).y() && at(1).x() > at(1).z());
  for (int i = 0; i < 10; ++i) EXPECT_GT((at(i / 10.) - at((i + 1) / 10.)).norm(), 0.1) << i;  // no two steps alike
  for (int i = 0; i <= 10; ++i) EXPECT_GT(at(i / 10.).maxCoeff(), 0.7) << i;                   // seen on the dark background
  EXPECT_GT(shiftColor(ShiftPart::Height, 1).x(), shiftColor(ShiftPart::Height, 1).z());       // up: red
  EXPECT_LT(shiftColor(ShiftPart::Height, -1).x(), shiftColor(ShiftPart::Height, -1).z());     // down: blue
  EXPECT_EQ(at(7), at(1));
}

TEST(PathShift, LinesStandSquareToThePath) {
  auto path = line(6);
  path[3].position = path[2].position;  // stood still
  path[5].position = {4, 3, 9};         // turned left, and climbed
  const auto s = *pathShift(path, {}, path, {});
  EXPECT_LT((besideAt(s, 1) - Vector3d(0, 1, 0)).norm(), 1e-9);
  EXPECT_LT((besideAt(s, 5) - Vector3d(-1, 0, 0)).norm(), 1e-9);
  for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(besideAt(s, i).norm(), 1, 1e-9);
  const std::vector<TrajectoryPoint> parked(3, path[0]);
  EXPECT_NEAR(besideAt(*pathShift(parked, {}, parked, {}), 1).norm(), 1, 1e-9);
}
TEST(PathShift, MatchesByTimeWhenAsManyNodesWereInsertedAsDeleted) {
  const auto before = line(10);
  auto after = before;
  after.insert(after.begin() + 3, {2.5, {2.5, 0, 0}, {0, 0, 0}});
  after.erase(after.begin() + 7);
  ASSERT_EQ(after.size(), before.size());
  const auto s = pathShift(before, {}, after, {});
  ASSERT_TRUE(s);
  EXPECT_EQ(summarize(*s, ShiftPart::Total).largest, 0);
  EXPECT_FALSE(pathMoved(before, {}, after, {}));  // inserting and deleting move nothing
  after[1].position.y() = 1;
  EXPECT_TRUE(pathMoved(before, {}, after, {}));
}
