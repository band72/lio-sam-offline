#include <gtest/gtest.h>

#include "lio_sam_offline/image_projection.hpp"
#include "lio_sam_offline/map_optimization.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

namespace {

Config boxConfig() {
  Config c = vlp16();
  c.mappingProcessInterval = 0;
  c.odometrySurfLeafSize = c.mappingSurfLeafSize = 0.2f;
  c.mappingCornerLeafSize = 0.1f;
  c.edgeFeatureMinValidNum = 3;
  c.surroundingkeyframeAddingDistThreshold = 0.3f;
  return c;
}

MappingInput seenFrom(const Config& c, double t, double x, double y, double yaw = 0) {
  ImageProjection p(c);
  for (int i = -10; i <= 60; ++i) p.addImu(imuAt(t + i * 0.002));
  const auto scan = p.project(boxScan(t, x, y, yaw));
  return {scan->stampNs, extractFeatures(*scan, c), true, {0, 0, float(yaw)}, {}};
}

// Drives 1.5 m along x and 0.6 m along y while turning 0.3 rad.
std::vector<MappingResult> drive(MapOptimization& m, const Config& c) {
  std::vector<MappingResult> out;
  for (int i = 0; i <= 30; ++i) out.push_back(m.add(seenFrom(c, 100 + 0.1 * i, 0.05 * i, 0.02 * i, 0.01 * i)).value());
  return out;
}

}  // namespace

TEST(Pose, ConvertsToTransformAndBack) {
  Pose p;
  p.roll = 0.1f; p.pitch = -0.2f; p.yaw = 0.3f; p.x = 1; p.y = 2; p.z = 3;
  const auto t = p.transform();
  EXPECT_FLOAT_EQ(t.translation().y(), 2);
  EXPECT_NEAR(t(2, 0), std::sin(0.2), 1e-6);  // Rz * Ry * Rx
  const Pose q = Pose::from(t);
  EXPECT_NEAR(q.roll, 0.1, 1e-6);
  EXPECT_NEAR(q.pitch, -0.2, 1e-6);
  EXPECT_NEAR(q.yaw, 0.3, 1e-6);
  EXPECT_FLOAT_EQ(q.z, 3);
}

TEST(MapOptimization, WaitsForImuBeforeStarting) {
  const auto c = boxConfig();
  MapOptimization m(c);
  auto in = seenFrom(c, 100, 0, 0);
  in.imuAvailable = false;
  EXPECT_FALSE(m.add(in));
  EXPECT_TRUE(m.keyframes().empty());
}

TEST(MapOptimization, FirstScanStartsAtOriginWithImuTilt) {
  auto c = boxConfig();
  auto in = seenFrom(c, 100, 0, 0);
  in.imuRollPitchYaw = {0.1f, 0.05f, 1.0f};
  for (bool useHeading : {false, true}) {
    c.useImuHeadingInitialization = useHeading;
    MapOptimization m(c);
    const auto r = m.add(in);
    ASSERT_TRUE(r);
    EXPECT_TRUE(r->isKeyframe);
    EXPECT_NEAR(r->pose.roll, 0.1, 1e-5);
    EXPECT_NEAR(r->pose.pitch, 0.05, 1e-5);
    EXPECT_NEAR(r->pose.yaw, useHeading ? 1.0 : 0.0, 1e-5);
    EXPECT_NEAR(r->pose.x, 0, 1e-5);
  }
}

TEST(MapOptimization, FollowsMotion) {
  const auto c = boxConfig();
  MapOptimization m(c);
  const auto r = drive(m, c).back();
  // In this bare room LIO-SAM falls 7 cm short along x; upstream's code gives the same 1.43237.
  EXPECT_NEAR(r.pose.x, 1.43237, 0.005);
  EXPECT_NEAR(r.pose.y, 0.6, 0.03);
  EXPECT_NEAR(r.pose.z, 0, 0.03);
  EXPECT_NEAR(r.pose.yaw, 0.3, 0.01);
  EXPECT_NEAR(r.incremental.x, r.pose.x, 0.01);
  EXPECT_FALSE(r.degenerate);
}

TEST(MapOptimization, PredictionBridgesALargeJump) {
  const auto c = boxConfig();
  MapOptimization m(c);
  auto a = seenFrom(c, 100, 0, 0), b = seenFrom(c, 100.1, 0, 0), d = seenFrom(c, 100.2, 2, 0);
  a.predicted = b.predicted = Pose{};
  b.predicted->x = 50;  // the prediction has its own origin: only its change counts
  a.predicted->x = 50;
  d.predicted = b.predicted;
  d.predicted->x = 52;
  m.add(a);
  m.add(b);
  EXPECT_NEAR(m.add(d)->pose.x, 2, 0.05);
}

TEST(MapOptimization, AddsKeyframesOnlyAfterMoving) {
  const auto c = boxConfig();
  MapOptimization still(c), moving(c);
  for (int i = 0; i < 5; ++i) still.add(seenFrom(c, 100 + 0.1 * i, 0, 0));
  EXPECT_EQ(still.keyframes().size(), 1u);
  drive(moving, c);
  EXPECT_GE(moving.keyframes().size(), 5u);
  EXPECT_LE(moving.keyframes().size(), 9u);
}

TEST(MapOptimization, HonoursProcessInterval) {
  auto c = boxConfig();
  c.mappingProcessInterval = 0.15;
  MapOptimization m(c);
  EXPECT_TRUE(m.add(seenFrom(c, 100, 0, 0)));
  EXPECT_FALSE(m.add(seenFrom(c, 100.1, 0, 0)));
  EXPECT_TRUE(m.add(seenFrom(c, 100.2, 0, 0)));
}

TEST(MapOptimization, FeaturelessScanHoldsPosition) {
  const auto c = boxConfig();
  MapOptimization m(c);
  const auto before = drive(m, c).back();
  auto blank = seenFrom(c, 103.1, 0, 0, 0.3);
  blank.features = {};
  const auto r = m.add(blank);
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->pose.x, before.pose.x, 1e-3);
  EXPECT_NEAR(r->incremental.x, before.incremental.x, 1e-3);
}

TEST(MapOptimization, SameResultForAnyCoreCountAndEveryRun) {
  auto c = boxConfig();
  std::vector<MappingResult> runs[3];
  const int cores[] = {1, 8, 8};
  for (int i = 0; i < 3; ++i) {
    c.numberOfCores = cores[i];
    MapOptimization m(c);
    runs[i] = drive(m, c);
  }
  for (int i = 1; i < 3; ++i)
    for (std::size_t k = 0; k < runs[0].size(); ++k) {
      ASSERT_EQ(runs[i][k].pose.x, runs[0][k].pose.x);
      ASSERT_EQ(runs[i][k].pose.yaw, runs[0][k].pose.yaw);
      ASSERT_EQ(runs[i][k].incremental.y, runs[0][k].incremental.y);
    }
}

TEST(MapOptimization, GlobalMapPutsWallsInPlace) {
  const auto c = boxConfig();
  MapOptimization m(c);
  drive(m, c);
  const auto map = m.globalMap();
  ASSERT_GT(map.size(), 5000u);
  std::size_t off = 0;
  for (const auto& p : map) off += std::abs(p.x) > 10.1f || std::abs(p.y) > 6.1f || std::abs(p.z) > 1.1f;
  EXPECT_LT(off, map.size() / 100);
}
