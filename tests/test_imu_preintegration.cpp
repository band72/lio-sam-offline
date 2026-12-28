#include <gtest/gtest.h>

#include <cmath>

#include "lio_sam_offline/imu_preintegration.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

namespace {

constexpr double kGravity = 9.80511;
std::int64_t ns(double t) { return std::llround(t * 1e9); }

Config imuConfig() {
  Config c = vlp16();
  c.imuAccNoise = 0.1f;
  c.imuGyrNoise = 0.01f;
  c.imuAccBiasN = 1e-3f;
  c.imuGyrBiasN = 1e-4f;
  return c;
}

// Moves along x at `speed`, corrected at 10 Hz for `seconds`. The IMU data goes on for one more scan.
void cruise(ImuPreintegration& p, double speed, double seconds, double accBias = 0, double yaw = 0) {
  auto imu = imuAt(0);
  imu.linearAcceleration = {accBias, 0, kGravity};
  double fed = 100;
  const int scans = int(seconds * 10);
  for (int i = 0; i <= scans; ++i) {
    for (; fed < 100 + 0.1 * (i + 1) + 0.005; fed += 0.002) {
      imu.stampNs = ns(fed);
      p.addImu(imu);
    }
    Pose at;
    at.x = float(speed * 0.1 * i);
    at.yaw = float(yaw);
    p.correct(ns(100 + 0.1 * i), at, false);
  }
}
// The prediction one scan later.
std::optional<Pose> cruise(const Config& c, double speed, double seconds, double accBias = 0) {
  ImuPreintegration p(c);
  cruise(p, speed, seconds, accBias);
  return p.predict(ns(100 + 0.1 * (int(seconds * 10) + 1)));
}

}  // namespace

TEST(ImuPreintegration, NeedsTwoCorrections) {
  ImuPreintegration p(imuConfig());
  for (int i = 0; i < 200; ++i) p.addImu(imuAt(100 + i * 0.002));
  EXPECT_FALSE(p.predict(ns(100.05)));
  p.correct(ns(100.1), {}, false);
  EXPECT_FALSE(p.predict(ns(100.15)));
  p.correct(ns(100.2), {}, false);
  EXPECT_TRUE(p.predict(ns(100.3)));
}
TEST(ImuPreintegration, NoPredictionBeyondTheImuData) {
  ImuPreintegration p(imuConfig());
  for (int i = 0; i < 200; ++i) p.addImu(imuAt(100 + i * 0.002));
  p.correct(ns(100.1), {}, false);
  p.correct(ns(100.2), {}, false);
  EXPECT_FALSE(p.predict(ns(101)));
}
TEST(ImuPreintegration, StaysPutWhenStill) {
  const auto p = cruise(imuConfig(), 0, 2);
  ASSERT_TRUE(p);
  EXPECT_LT(std::hypot(p->x, p->y, p->z), 1e-3);
}
TEST(ImuPreintegration, LearnsSpeed) {
  // Starting at speed breaks LIO-SAM's assumption that the sensor starts at rest, so the prediction
  // is still 9 cm ahead of the true 4.65 m after 3 s. Upstream's code gives the same value.
  const auto p = cruise(imuConfig(), 1.5, 3);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->x, 4.742, 0.002);
}
TEST(ImuPreintegration, StaysAccuratePastGraphResets) {  // the graph restarts every 100 corrections
  const auto p = cruise(imuConfig(), 1.5, 25);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->x, 1.5 * 25.1, 0.02);
}
TEST(ImuPreintegration, ToleratesAccelerometerBias) {
  const auto p = cruise(imuConfig(), 1, 20, 0.05);
  ASSERT_TRUE(p);
  EXPECT_NEAR(p->x, 20.1, 0.02);
}
TEST(ImuPreintegration, PredictsLidarPoseNotImuPose) {
  auto c = imuConfig();
  c.extrinsicTrans = {0.5, -0.2, 0.3};
  const auto p = cruise(c, 0, 2);
  ASSERT_TRUE(p);
  EXPECT_LT(std::hypot(p->x, p->y, p->z), 1e-3);
}
TEST(ImuPreintegration, PredictsRotation) {
  ImuPreintegration p(imuConfig());
  double fed = 100;
  for (int i = 0; i <= 20; ++i) {
    for (; fed < 100 + 0.1 * (i + 1) + 0.005; fed += 0.002) {
      auto s = imuAt(fed, 0.5);
      s.linearAcceleration.z() = kGravity;
      p.addImu(s);
    }
    Pose at;
    at.yaw = float(0.05 * i);
    p.correct(ns(100 + 0.1 * i), at, false);
  }
  EXPECT_NEAR(p.predict(ns(102.1))->yaw, 1.05, 0.005);
}
TEST(ImuPreintegration, GivesVelocityAsTheSensorSeesIt) {  // moving along the map's x while facing its y
  ImuPreintegration p(imuConfig());
  cruise(p, 1.5, 25, 0, M_PI / 2);
  const auto v = p.velocity(ns(125), ns(125.1));
  ASSERT_TRUE(v);
  EXPECT_LT((*v - Eigen::Vector3f(0, -1.5f, 0)).norm(), 0.02);
}
TEST(ImuPreintegration, NoVelocityWithoutPrediction) {
  ImuPreintegration p(imuConfig());
  for (int i = 0; i < 200; ++i) p.addImu(imuAt(100 + i * 0.002));
  EXPECT_FALSE(p.velocity(ns(100.05), ns(100.15)));
  p.correct(ns(100.1), {}, false);
  p.correct(ns(100.2), {}, false);
  EXPECT_FALSE(p.velocity(ns(100.35), ns(101)));
  EXPECT_FALSE(p.velocity(ns(100.3), ns(100.3)));  // a scan that takes no time
}
