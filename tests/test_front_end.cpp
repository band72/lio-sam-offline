#include <gtest/gtest.h>

#include "lio_sam_offline/feature_extraction.hpp"
#include "lio_sam_offline/imu.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

static ProjectedScan projected(const Config& c, const LidarScan& scan, double yawRate = 0) {
  ImageProjection p(c);
  const double start = toSeconds(scan.stampNs);
  for (int i = -10; i <= 60; ++i) p.addImu(imuAt(start + i * 0.002, yawRate));
  auto out = p.project(scan);
  EXPECT_TRUE(out);
  return out.value_or(ProjectedScan{});
}

TEST(Imu, RollPitchYawMatchesRotationOrder) {
  const Eigen::Quaterniond q = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX());
  EXPECT_LT((rollPitchYaw(q) - Eigen::Vector3d(0.1, -0.2, 0.3)).norm(), 1e-12);
}
TEST(Imu, ExtrinsicsRotateReadings) {
  Config c;
  c.extrinsicRot << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  c.extrinsicRPY = c.extrinsicRot;
  ImuSample s;
  s.angularVelocity = {1, 0, 0};
  s.linearAcceleration = {0, 1, 0};
  const auto out = toLidarFrame(s, c);
  EXPECT_LT((out.angularVelocity - Eigen::Vector3d(0, 1, 0)).norm(), 1e-12);
  EXPECT_LT((out.linearAcceleration - Eigen::Vector3d(-1, 0, 0)).norm(), 1e-12);
  EXPECT_NEAR(rollPitchYaw(out.orientation).z(), M_PI / 2, 1e-12);
}
TEST(Imu, MissingOrientationFails) {
  ImuSample s;
  s.orientation.coeffs().setZero();
  EXPECT_THROW(toLidarFrame(s, Config{}), std::runtime_error);
}

TEST(ImageProjection, NeedsImuAcrossTheWholeScan) {
  ImageProjection p(vlp16());
  p.addImu(imuAt(99.99));
  p.addImu(imuAt(100.05));
  EXPECT_FALSE(p.project(roomScan(100)));
  p.addImu(imuAt(100.11));
  EXPECT_TRUE(p.project(roomScan(100)));
}
TEST(ImageProjection, EmptyScanGivesNothing) {
  ImageProjection p(vlp16());
  p.addImu(imuAt(0));
  p.addImu(imuAt(1));
  EXPECT_FALSE(p.project(LidarScan{500000000, {}}));
}
TEST(ImageProjection, OrdersPointsByRingThenColumn) {
  const auto s = projected(vlp16(), roomScan(100));
  ASSERT_EQ(s.ringBegin.size(), 17u);
  EXPECT_EQ(s.ringBegin.back(), int(s.cloud.size()));
  EXPECT_GT(s.cloud.size(), 28000u);
  for (int r = 0; r < 16; ++r)
    for (int i = s.ringBegin[r] + 1; i < s.ringBegin[r + 1]; ++i) ASSERT_LT(s.column[i - 1], s.column[i]);
}
TEST(ImageProjection, AppliesRangeAndRingLimits) {
  auto c = vlp16();
  c.lidarMaxRange = 50;
  LidarScan scan{100000000000, {}};
  scan.points = {{0.5f, 0, 0, 1, 0, 0}, {60, 0, 0, 1, 0, 0}, {5, 0, 0, 1, 16, 0}, {5, 0, 0, 1, 3, 0.f}};
  const auto s = projected(c, scan);
  ASSERT_EQ(s.cloud.size(), 1u);
  EXPECT_FLOAT_EQ(s.range[0], 5);
}
TEST(ImageProjection, KeepsFirstPointInACell) {
  LidarScan scan{100000000000, {{5, 0, 0, 1, 0, 0}, {7, 0, 0, 1, 0, 0}}};
  const auto s = projected(vlp16(), scan);
  ASSERT_EQ(s.cloud.size(), 1u);
  EXPECT_FLOAT_EQ(s.range[0], 5);
}
TEST(ImageProjection, StationaryScanIsUnchanged) {
  const auto s = projected(vlp16(), roomScan(100));
  ASSERT_FALSE(s.cloud.empty());
  for (const auto& p : s.cloud) ASSERT_NEAR(std::max(std::abs(p.x) / 10, std::abs(p.y) / 6), 1, 1e-4);
}
TEST(ImageProjection, RemovesRotationDuringTheScan) {
  const auto s = projected(vlp16(), roomScan(100, 1.0), 1.0);  // ~6 degrees during the scan
  ASSERT_FALSE(s.cloud.empty());
  EXPECT_TRUE(s.imuAvailable);
  for (const auto& p : s.cloud) ASSERT_NEAR(std::max(std::abs(p.x) / 10, std::abs(p.y) / 6), 1, 3e-3);
}
TEST(ImageProjection, RemovesTravelDuringTheScan) {  // 30 cm during the scan
  ImageProjection p(vlp16());
  for (int i = -10; i <= 60; ++i) p.addImu(imuAt(100 + i * 0.002));
  const auto s = p.project(boxScan(100, 0, 0, 0, {2.4, 1.8}), Eigen::Vector3f(2.4f, 1.8f, 0));
  ASSERT_TRUE(s);
  for (const auto& q : s->cloud) {
    if (std::hypot(q.x - 5, q.y - 2) < 0.6) continue;  // the pillar
    ASSERT_NEAR(std::max({std::abs(q.x) / 10, std::abs(q.y) / 6, std::abs(q.z)}), 1, 1e-4);
  }
}
TEST(ImageProjection, ReportsAttitudeAtScanStart) {
  ImageProjection p(vlp16());
  for (int i = -10; i <= 60; ++i) p.addImu(imuAt(100 + i * 0.002, 0, i <= 0 ? 0.5 : 0.9));
  EXPECT_NEAR(p.project(roomScan(100))->imuRollPitchYaw.z(), 0.5, 1e-6);
}

TEST(FeatureExtraction, FindsRoomCornersAndWalls) {
  const auto c = vlp16();
  const auto f = extractFeatures(projected(c, roomScan(100)), c);
  EXPECT_GT(f.surfaces.size(), 500u);
  ASSERT_GE(f.corners.size(), 32u);
  for (const auto& p : f.corners) {
    EXPECT_NEAR(std::abs(p.x), 10, 0.5);
    EXPECT_NEAR(std::abs(p.y), 6, 0.5);
  }
}
TEST(FeatureExtraction, HandlesTinyScans) {
  const auto c = vlp16();
  for (int n = 0; n < 14; ++n) {
    LidarScan scan{100000000000, {}};
    for (int i = 0; i < n; ++i) scan.points.push_back({5, 0.1f * float(i), 0, 1, 0, 0});
    if (n)
      extractFeatures(projected(c, scan), c);
    else
      extractFeatures(ProjectedScan{}, c);
  }
}
