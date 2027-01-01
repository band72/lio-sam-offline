#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>

#include "../src/platform.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;
namespace fs = std::filesystem;

namespace {

// 101 keyframes, 1 m apart along x, slightly tilted. Point k is keyframe k's corner.
Map straight() {
  std::vector<TrajectoryPoint> path;
  for (int i = 0; i <= 100; ++i) path.push_back({double(i), {double(i), 0, 0.1 * i}, {0.02, -0.03, 0.5}});
  return makeMap(path, {{0, 2, 0}}, {{1, 0, 0}, {0, 0, 1}});
}
// Every point must still be where its keyframe saw it.
void expectPointsFollow(const Map& m) {
  for (std::size_t i = 0; i < m.cloud->size(); ++i) {
    const Sighting s = sightingOf(m, i);
    const Vector3d local = i < m.sizes.size()         ? Vector3d(0, 2, 0)
                           : (i - m.sizes.size()) % 2 ? Vector3d(0, 0, 1)
                                                      : Vector3d(1, 0, 0);
    ASSERT_LT((s.local - local).norm(), 1e-4) << i;
  }
}

}  // namespace

TEST(PathEdit, ShiftsTheStretchAndFadesOnBothSides) {
  const Map m = straight(), out = moveStretch(m, {60, 40}, {{0, 2, 1}, {0, 0, 0}}, 10);  // ends in either order
  for (std::size_t k = 0; k <= 100; ++k) {
    const Vector3d d = out.trajectory[k].position - m.trajectory[k].position;
    if (k >= 40 && k <= 60) {
      EXPECT_LT((d - Vector3d(0, 2, 1)).norm(), 1e-9);
    }
    if (k <= 29 || k >= 71) {
      EXPECT_EQ(d.norm(), 0);
    }
    if (k > 0) {  // no jump
      EXPECT_LT((d - (out.trajectory[k - 1].position - m.trajectory[k - 1].position)).norm(), 0.4);
    }
    EXPECT_EQ(out.trajectory[k].rollPitchYaw, m.trajectory[k].rollPitchYaw);
  }
  expectPointsFollow(out);
  EXPECT_EQ(m.trajectory[50].position.y(), 0);  // the input is untouched
  EXPECT_LT(std::abs((*m.cloud)[0].z - straight().cloud->at(0).z), 1e-9);
}
TEST(PathEdit, TurnsAboutTheMiddle) {
  const Map m = straight();
  const double angle = 0.1;
  const Map out = moveStretch(m, {40, 60}, {{0, 0, 0}, {0, 0, angle}}, 5);
  EXPECT_LT((out.trajectory[50].position - m.trajectory[50].position).norm(), 1e-9);
  EXPECT_NEAR(out.trajectory[60].position.y(), 10 * std::sin(angle), 1e-9);
  EXPECT_NEAR(out.trajectory[60].position.z(), m.trajectory[60].position.z(), 1e-9);
  EXPECT_NEAR(out.trajectory[50].rollPitchYaw.x(), 0.02, 1e-9);
  EXPECT_NEAR(out.trajectory[50].rollPitchYaw.y(), -0.03, 1e-9);
  EXPECT_NEAR(out.trajectory[50].rollPitchYaw.z(), 0.5 + angle, 1e-9);
  expectPointsFollow(out);
}
TEST(PathEdit, TiltsInThreeDimensions) {
  const Map m = straight(), out = moveStretch(m, {40, 60}, {{0, 0, 0}, {0, 0.1, 0}}, 5);
  EXPECT_LT(out.trajectory[60].position.z(), m.trajectory[60].position.z() - 0.9);
  expectPointsFollow(out);
}
TEST(PathEdit, FlatChangeKeepsHeightAndTilt) {
  const PathChange c = PathChange{{1, 2, 3}, {0.1, 0.2, 0.3}}.flat();
  const Map m = straight(), out = moveStretch(m, {10, 90}, c, 5);
  for (std::size_t k = 0; k <= 100; ++k) {
    EXPECT_NEAR(out.trajectory[k].position.z(), m.trajectory[k].position.z(), 1e-9);
    EXPECT_NEAR((out.trajectory[k].rollPitchYaw - m.trajectory[k].rollPitchYaw).head<2>().norm(), 0, 1e-9);
  }
}
TEST(PathEdit, WorksAtTheEndsOfThePathAndWithoutFading) {
  const Map m = straight(), out = moveStretch(m, {0, 100}, {{0, 1, 0}, {0, 0, 0}}, 10);
  EXPECT_NEAR(out.trajectory.front().position.y(), 1, 1e-9);
  EXPECT_NEAR(out.trajectory.back().position.y(), 1, 1e-9);
  const Map sharp = moveStretch(m, {5, 5}, {{0, 1, 0}, {0, 0, 0}}, 0);
  EXPECT_EQ(sharp.trajectory[4].position.y(), 0);
  EXPECT_EQ(sharp.trajectory[5].position.y(), 1);
}
TEST(PathEdit, DeletingTakesPointsAndSightingsAlong) {
  Map m = straight();
  m.landmarks = {{"A", {sightingOf(m, 10), sightingOf(m, 50), sightingOf(m, 90)}, {}},
                 {"B", {sightingOf(m, 45)}, Vector3d(1, 2, 3)}};
  const Vector3d late = positionOf(m, m.landmarks[0].seen[2]);
  m.loops = {{90, 10}, {50, 5}, {95, 45}};
  const Map out = deleteStretch(m, {40, 60});
  ASSERT_EQ(out.loops.size(), 1u);  // the others ended on the stretch
  EXPECT_TRUE(out.loops[0].now == 69 && out.loops[0].before == 10);
  EXPECT_EQ(out.trajectory.size(), 80u);
  EXPECT_EQ(out.sizes.size(), 80u);
  EXPECT_EQ(out.cloud->size(), 240u);
  EXPECT_EQ(out.trajectory[40].time, 61);
  expectPointsFollow(out);
  ASSERT_EQ(out.landmarks[0].seen.size(), 2u);
  EXPECT_EQ(out.landmarks[0].seen[1].keyframe, 69u);
  EXPECT_LT((positionOf(out, out.landmarks[0].seen[1]) - late).norm(), 1e-9);
  EXPECT_TRUE(out.landmarks[1].seen.empty());  // still listed, to be placed again
  EXPECT_EQ(m.trajectory.size(), 101u);
}
TEST(PathEdit, RefusesWhatItCannotDo) {
  Map m = straight();
  EXPECT_THROW(deleteStretch(m, {0, 99}), std::runtime_error);
  EXPECT_THROW(moveStretch(m, {0, 101}, {}, 1), std::runtime_error);
  m.sizes.clear();
  EXPECT_THROW(moveStretch(m, {0, 1}, {}, 1), std::runtime_error);
}

TEST(PathEdit, SmoothsJitterButKeepsBends) {
  // A bend of 40 m radius with 5 cm and 0.01 radians of jitter.
  std::vector<TrajectoryPoint> clean, rough;
  for (int i = 0; i <= 100; ++i) {
    const double a = i / 40.0, sign = i % 2 ? 1 : -1;
    clean.push_back({double(i), {40 * std::sin(a), 40 - 40 * std::cos(a), 0}, {0, 0, std::remainder(a, 2 * M_PI)}});
    rough.push_back(clean.back());
    rough.back().position.z() += 0.05 * sign;
    rough.back().rollPitchYaw.x() += 0.01 * sign;
  }
  const Map m = makeMap(rough, {{0, 2, 0}}, {{1, 0, 0}, {0, 0, 1}}), out = smoothStretch(m, {10, 90}, 8);
  for (std::size_t k = 0; k <= 100; ++k) {
    const double off = (out.trajectory[k].position - clean[k].position).norm(),
                 tilt = std::abs(out.trajectory[k].rollPitchYaw.x());
    if (k <= 10 || k >= 90) {
      EXPECT_EQ(out.trajectory[k].position, m.trajectory[k].position);
    } else if (k >= 18 && k <= 82) {
      EXPECT_LT(off, 0.01) << k;
      EXPECT_LT(tilt, 0.002) << k;
    }
  }
  expectPointsFollow(out);
  EXPECT_THROW(smoothStretch(m, {10, 90}, 0), std::runtime_error);
}
namespace {
// straight(), with four scans along each meter, the last of them the next keyframe's own.
Map scanned() {
  Map m = straight();
  for (std::size_t k = 0; k < m.trajectory.size(); ++k) m.trajectory[k].timeNs = std::int64_t(k) * 1000000000;
  for (std::size_t k = 0; k + 1 < m.trajectory.size(); ++k)
    for (int j = 1; j <= 4; ++j) {
      Eigen::Isometry3d rel = m.trajectory[k].transform().inverse() * m.trajectory[k + 1].transform();
      if (j < 4) rel = Eigen::Translation3d(j / 4.0, 0.1, 0) * Eigen::Isometry3d::Identity();
      m.scans.push_back({std::int64_t(k) * 1000000000 + j * 250000000, std::uint32_t(k), rel});
    }
  return m;
}
void expectSamePlaces(const Map& a, const Map& b) {
  const auto x = scanPoses(a), y = scanPoses(b);
  ASSERT_EQ(x.size(), y.size());
  for (std::size_t i = 0; i < x.size(); ++i) ASSERT_LT((x[i].matrix() - y[i].matrix()).norm(), 1e-9) << i;
}
}  // namespace

TEST(PathEdit, InsertsANodeAtAScanAndMovesNothing) {
  Map m = scanned();
  m.trajectory[11].position.z() += 0.4;  // as if Adjust had moved it otherwise than node 10
  m.landmarks = {{"A", {sightingOf(m, 50)}, {}}};
  m.loops = {{60, 5}};
  m.unadjusted = m.trajectory;
  const std::size_t scan = 41;  // the second scan after node 10
  const Map out = insertNode(m, scan);
  ASSERT_EQ(out.trajectory.size(), 102u);
  EXPECT_EQ(out.trajectory[11].timeNs, m.scans[scan].timeNs);
  EXPECT_LT((out.trajectory[11].position - scanPoses(m)[scan].translation()).norm(), 1e-9);
  EXPECT_EQ(out.sizes[11].corners + out.sizes[11].surfaces, 0u);
  EXPECT_EQ(out.cloud->size(), m.cloud->size());
  EXPECT_EQ(out.unadjusted.size(), 102u);
  EXPECT_EQ(out.loops[0].now, 61u);
  EXPECT_EQ(out.loops[0].before, 5u);
  EXPECT_EQ(out.landmarks[0].seen[0].keyframe, 51u);
  EXPECT_LT((positionOf(out, out.landmarks[0].seen[0]) - positionOf(m, m.landmarks[0].seen[0])).norm(), 1e-9);
  EXPECT_FALSE(out.history.edited);
  EXPECT_TRUE(isNode(out, scan));
  EXPECT_TRUE(isInsertedNode(out, 11));
  EXPECT_FALSE(isInsertedNode(out, 10));
  expectSamePlaces(m, out);
  expectSamePlaces(m, insertNode(out, 40));  // a second one beside it
}
TEST(PathEdit, RemovingAnInsertedNodeGivesBackThePath) {
  const Map m = scanned(), in = insertNode(m, 41), out = removeNode(in, 11);
  ASSERT_EQ(out.trajectory.size(), 101u);
  EXPECT_EQ(out.scans.size(), m.scans.size());
  EXPECT_EQ(out.sizes.size(), 101u);
  expectSamePlaces(m, out);
  EXPECT_THROW(removeNode(m, 11), std::runtime_error);  // an ordinary node
}
TEST(PathEdit, RefusesToInsertWhereItCannot) {
  const Map m = scanned();
  EXPECT_THROW(insertNode(m, 3), std::runtime_error);  // node 1's own scan
  EXPECT_THROW(insertNode(m, m.scans.size()), std::runtime_error);
  EXPECT_THROW(insertNode(straight(), 0), std::runtime_error);  // no scans recorded
}
TEST(PathEdit, AnInsertedNodeCanBeMovedSavedAndAdjusted) {
  const Map in = insertNode(scanned(), 41);
  const Map moved = moveStretch(in, {11, 11}, {{0, 1, 0}, {0, 0, 0}}, 2);
  EXPECT_NEAR(moved.trajectory[11].position.y() - in.trajectory[11].position.y(), 1, 1e-9);
  EXPECT_GT(moved.trajectory[10].position.y() - in.trajectory[10].position.y(), 0.1);
  const auto to = fs::temp_directory_path() / ("lio_insert_" + std::to_string(platform::processId()));
  fs::remove_all(to);
  saveMap(moved, to.string());
  Map again = openMap(to.string());
  fs::remove_all(to);
  EXPECT_EQ(again.trajectory.size(), 102u);
  EXPECT_EQ(again.scans.size(), moved.scans.size());
  EXPECT_EQ(again.sizes.size(), 102u);
  again.landmarks = {{"A", {sightingOf(again, 20), sightingOf(again, 80)}, {}}};  // Adjust needs something to do
  EXPECT_NO_THROW(adjust(again));
}
TEST(PathEdit, AnInsertedNodeTakesNothingOfAnOldAdjustmentWithIt) {
  Map m = scanned();
  m.unadjusted = m.trajectory;
  m.trajectory[11].position.z() += 0.4;  // Adjust bent the step from node 10 to 11
  const Map out = insertNode(m, 41);
  Map was = m;
  was.trajectory = m.unadjusted;
  EXPECT_LT((out.unadjusted[11].position - scanPoses(was)[41].translation()).norm(), 1e-9);
}
TEST(PathEdit, RemovingADraggedInsertedNodePutsItsScansBack) {
  const Map m = scanned(), in = insertNode(m, 41);
  const Map dragged = moveStretch(in, {11, 11}, {{0, 2, 0}, {0, 0, 0}}, 0);
  expectSamePlaces(m, removeNode(dragged, 11));
}
TEST(PathEdit, DeletingTheNodeBeforeAnInsertedOneLeavesItRemovable) {
  const Map m = scanned(), in = insertNode(m, 41);  // node 11
  const Map cut = deleteStretch(in, {10, 10});
  ASSERT_TRUE(isInsertedNode(cut, 10));
  const Map out = removeNode(cut, 10);
  // What followed the inserted node is still there, where it was.
  EXPECT_EQ(out.scans.size(), cut.scans.size());
  const auto was = scanPoses(cut), is = scanPoses(out);
  for (std::size_t i = 0; i < was.size(); ++i) ASSERT_LT((was[i].matrix() - is[i].matrix()).norm(), 1e-9) << i;
}
