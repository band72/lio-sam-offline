#include <gtest/gtest.h>

#include <cmath>

#include "cdr_writer.hpp"
#include "lio_sam_offline/imu.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "sensors.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

namespace {

// Like a Mid-360: four beams that each draw a winding curve, never the same twice, in the room of boxScan().
LidarScan livoxScan(double start, double x, double y) {
  LidarScan scan;
  scan.sensor = SensorType::Livox;
  scan.stampNs = std::llround(start * 1e9);
  constexpr int kPoints = 5000;
  for (int i = 0; i < kPoints; ++i)
    for (int line = 0; line < 4; ++line) {
      const double t = 0.1 * i / kPoints, turn = -2 * M_PI * 170 * (start + t) + line * 0.4;
      const double up = (22 + 28 * std::sin(2 * M_PI * 23.7 * (start + t) + line)) * M_PI / 180;
      const double c = std::cos(turn), s = std::sin(turn);
      double wall = std::min(((c > 0 ? 10 : -10) - x) / c, ((s > 0 ? 6 : -6) - y) / s);
      const double px = 5 - x, py = 2 - y, along = px * c + py * s, off = px * s - py * c;
      if (along > 0 && std::abs(off) < 0.5) wall = std::min(wall, along - std::sqrt(0.25 - off * off));
      const double rise = std::tan(up), flat = std::min(wall, (rise > 0 ? 3 : 1) / std::max(1e-6, std::abs(rise)));
      scan.points.push_back({float(flat * c), float(flat * s), float(flat * rise), 1, std::uint16_t(line), float(t)});
    }
  return scan;
}

std::vector<std::byte> livoxMessage(const std::vector<std::uint8_t>& tags) {
  CdrWriter w;
  w.header(100, 500, "livox").put<std::uint64_t>(100000000500).put<std::uint32_t>(tags.size());
  for (int i = 0; i < 4; ++i) w.put<std::uint8_t>(i);
  w.put<std::uint32_t>(tags.size());
  for (std::size_t i = 0; i < tags.size(); ++i)
    w.put<std::uint32_t>(i * 1000000).put(1.f + i).put(2.f).put(3.f).put<std::uint8_t>(77).put(tags[i]).put<std::uint8_t>(i % 4);
  return w.bytes;
}

}  // namespace

TEST(Sensors, EveryPresetLoadsAndCanWork) {
  ASSERT_GE(sensorPresets().size(), 10u);
  for (const auto& p : sensorPresets()) {
    const Config c = presetConfig(p.name);
    EXPECT_NO_THROW(checkConfig(c)) << p.name;
    EXPECT_TRUE(c.unknownKeys.empty()) << p.name << ": " << c.unknownKeys[0];
    EXPECT_FALSE(p.label.empty());
    const std::string make = p.name.substr(0, p.name.find('/'));
    for (const auto* s : allSensors())
      if (s->type == c.sensor) {
        EXPECT_EQ(make, s->name);
      }
    EXPECT_NEAR(c.extrinsicRot.determinant(), 1, 1e-9) << p.name;
  }
  EXPECT_EQ(presetConfig("velodyne/vlp16").N_SCAN, 16);
}
TEST(Sensors, OusterWithAnExternalImuTakesItsTopicsAndNoMounting) {
  const Config c = presetConfig("ouster/os64-external-imu");
  EXPECT_EQ(c.pointCloudTopic, "/points_raw");
  EXPECT_EQ(c.imuTopic, "/imu_correct");
  EXPECT_TRUE(c.imuHasOrientation);
  EXPECT_TRUE(c.extrinsicRot.isIdentity());
  EXPECT_TRUE(c.extrinsicRPY.isIdentity());
  EXPECT_TRUE(c.extrinsicTrans.isZero());
  EXPECT_EQ(c.N_SCAN, 64);
  EXPECT_EQ(c.Horizon_SCAN, 1024);
}
TEST(Sensors, UnknownModelAndRieglSayWhy) {
  const auto why = [](const char* name) {
    try {
      presetConfig(name);
    } catch (const std::runtime_error& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  EXPECT_NE(why("velodyne/x").find("velodyne/vlp16"), std::string::npos);
  EXPECT_NE(why("riegl/vux240").find("overlap"), std::string::npos);
}
TEST(Sensors, ReadsLivoxCustomMessages) {
  const auto b = livoxMessage({0, 0x10, 0x20, 0x30, 0});  // the third and fourth are probably noise
  const LidarScan s = decodeLidar("livox_ros_driver2/msg/CustomMsg", b.data(), b.size());
  EXPECT_EQ(s.sensor, SensorType::Livox);
  EXPECT_EQ(s.stampNs, 100000000500);
  ASSERT_EQ(s.points.size(), 3u);
  EXPECT_EQ(s.points[1].x, 2);
  EXPECT_EQ(s.points[1].ring, 1);
  EXPECT_EQ(s.points[1].intensity, 77);
  EXPECT_NEAR(s.points[2].time, 0.004, 1e-9);
  EXPECT_THROW(decodeLidar("livox_ros_driver2/msg/CustomMsg", b.data(), b.size() - 5), std::runtime_error);
}
TEST(Sensors, HugeLivoxCountIsRefusedNotAllocated) {
  auto b = livoxMessage({});
  poke<std::uint32_t>(b, b.size() - 4, 0xffffffff);
  EXPECT_THROW(decodeLidar("livox_ros_driver2/msg/CustomMsg", b.data(), b.size()), std::runtime_error);
}
TEST(Sensors, ReadsLivoxPointCloud2) {
  // 26 bytes per point, exactly as livox_ros_driver2 packs them.
  std::vector<std::byte> d(26);
  poke(d, 0, 1.f), poke(d, 4, 2.f), poke(d, 8, 3.f), poke(d, 12, 99.f);
  poke<std::uint8_t>(d, 16, 0), poke<std::uint8_t>(d, 17, 3), poke(d, 18, 1573567236.05 * 1e9);
  const auto b = cloudMessage(
      1573567236,
      {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"tag", 16, 2}, {"line", 17, 2}, {"timestamp", 18, 8}}, 26,
      d);
  const LidarScan s = decodeLidar("sensor_msgs/msg/PointCloud2", b.data(), b.size());
  EXPECT_EQ(s.sensor, SensorType::Livox);
  ASSERT_EQ(s.points.size(), 1u);
  EXPECT_EQ(s.points[0].ring, 3);
  EXPECT_NEAR(s.points[0].time, 0.05, 1e-6);
}
TEST(Sensors, RefusesLivoxDataWithOtherSettingsAndTheReverse) {
  Mapper spinning(boxConfig()), other(presetConfig("livox/mid360"));
  EXPECT_THROW(spinning.addScan(livoxScan(100, 0, 0)), std::runtime_error);
  EXPECT_THROW(other.addScan(boxScan(100, 0, 0)), std::runtime_error);
}
TEST(Sensors, NoticesAccelerationInG) {
  Config c = presetConfig("livox/mid360");
  ImuSample s = imuAt(100);
  s.linearAcceleration = {0, 0, 1};
  EXPECT_NEAR(ImuPreparer(c)(s).linearAcceleration.z(), c.imuGravity, 1e-5);
  c.imuAccelerationInG = false;
  EXPECT_THROW(ImuPreparer{c}(s), std::runtime_error);
}
TEST(Sensors, WorksOutTiltWithoutAnOrientation) {
  Config c;
  c.imuHasOrientation = false;
  // Mounted rolled by 0.3 rad, then pitched at 0.2 rad/s for 2 s while shaking. Shaking from the very first sample
  // cannot be told from gravity, so then only the end has to be right.
  for (const int stillSamples : {200, 0}) {
    ImuPreparer prepare(c);
    Eigen::Quaterniond truth(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()));
    ImuSample out;
    double worst = 0;
    for (int i = 0; i <= 1000; ++i) {
      ImuSample s;
      s.stampNs = 100000000000 + i * 5000000LL;
      s.orientation.coeffs().setZero();  // what drivers send when there is none
      s.angularVelocity = {0, i > 200 && i <= 600 ? 0.2 : 0, 0};
      truth = truth * Eigen::AngleAxisd(s.angularVelocity.y() * 0.005, Eigen::Vector3d::UnitY());
      const double shake = i < stillSamples ? 0 : 1.5 * std::sin((i - stillSamples) * 0.06);
      s.linearAcceleration = truth.inverse() * Eigen::Vector3d(shake, 0, 9.80511);
      out = prepare(s);
      worst = std::max(worst, (out.orientation * Eigen::Vector3d::UnitX() - truth * Eigen::Vector3d::UnitX()).norm());
    }
    if (stillSamples > 0) {
      EXPECT_LT(worst, 0.05);
    }
    EXPECT_LT((rollPitchYaw(out.orientation) - rollPitchYaw(truth)).norm(), 0.03) << stillSamples;
  }
}
TEST(Sensors, MapsWithALivox) {
  Config c = presetConfig("livox/mid360");
  c.odometrySurfLeafSize = c.mappingSurfLeafSize = 0.2f;
  c.mappingCornerLeafSize = 0.1f;
  c.surroundingkeyframeAddingDistThreshold = 0.3f;
  c.extrinsicTrans.setZero();
  Mapper m(c);
  constexpr int kScans = 60;
  int next = 0;
  for (int i = -50; i <= kScans * 20 + 40; ++i) {  // 200 Hz
    const double t = 100 + i * 0.005;
    if (next < kScans && t >= 100 + 0.1 * next) m.addScan(livoxScan(100 + 0.1 * next, 0, 0.03 * next - 1)), ++next;
    ImuSample s = imuAt(t);
    s.orientation.coeffs().setZero();
    s.linearAcceleration = {0, 0, 1};
    m.addImu(s);
  }
  m.finish();
  EXPECT_EQ(m.mapped(), std::size_t(kScans));
  ASSERT_GE(m.keyframes().size(), 4u);
  for (const auto& k : m.keyframes()) {
    const double at = 0.03 * (double(k.stampNs) * 1e-9 - 100) / 0.1;
    EXPECT_NEAR(k.pose.y, at, 0.1);
    EXPECT_NEAR(k.pose.x, 0, 0.1);
    EXPECT_NEAR(k.pose.z, 0, 0.1);
  }
}
