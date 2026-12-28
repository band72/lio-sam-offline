#include <gtest/gtest.h>

#include "lio_sam_offline/path_edit.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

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
