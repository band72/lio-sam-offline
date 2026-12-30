#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>

#include "lio_sam_offline/bag_reader.hpp"
#include "made_up_ouster.hpp"
#include "ouster_recording.hpp"
using namespace lio_sam_offline;

namespace {

struct Read {
  std::vector<LidarScan> scans;
  std::vector<ImuSample> imu;
};

class Recorder : public testing::Test {
 protected:
  void SetUp() override {
    path_ = (std::filesystem::path(testing::TempDir()) /
             (std::string("recorder-") + testing::UnitTest::GetInstance()->current_test_info()->name() + ".mcap"))
                .string();
    std::filesystem::remove(path_);
  }
  void TearDown() override { std::filesystem::remove(path_); }

  Read read() const {
    Read r;
    BagHandlers h;
    h.lidarTopic = "/ouster/points", h.imuTopic = "/ouster/imu";
    h.onLidar = [&](const LidarScan& s) { r.scans.push_back(s); };
    h.onImu = [&](const ImuSample& s) { r.imu.push_back(s); };
    readBag(path_, h);
    return r;
  }
  std::string path_;
};

constexpr std::int64_t kNow = 1800000000000000000;  // this computer's time when the first packet came

}  // namespace

TEST_F(Recorder, WritesWhatTheSensorSees) {
  const MadeUpOuster sensor;
  OusterRecording out(path_, sensor.format);
  for (int packet = 0; packet < 4 * 10; ++packet) {  // 10 turns
    out.addLidar(sensor.lidar(packet).data(), kNow + packet * 25000000);
    out.addImu(sensor.imu(packet).data());
  }
  out.close();
  EXPECT_EQ(out.counts().scans, 10u);
  EXPECT_EQ(out.counts().whole, 10u);
  EXPECT_EQ(out.counts().imu, 40u);
  EXPECT_FALSE(out.counts().lostData());
  EXPECT_NEAR(out.counts().seconds, 1, 0.01);

  const Read r = read();
  ASSERT_EQ(r.scans.size(), 10u);
  ASSERT_EQ(r.imu.size(), 40u);
  const LidarScan& scan = r.scans[2];
  EXPECT_EQ(scan.sensor, SensorType::Ouster);
  EXPECT_NEAR(double(scan.stampNs - kNow), 0.2e9, 0.03e9);  // the sensor's clock counts from when it was switched on
  ASSERT_EQ(scan.points.size(), 64u * 3);                   // ring 2 saw nothing
  // From Ouster's manual, for one point: ring 3, column 16, a quarter turn clockwise from x, its beam 3 degrees back.
  const double turn = 2 * M_PI * (1 - 16 / 64.), side = 3 * M_PI / 180, up = -20 * M_PI / 180, range = 7, origin = 0.012;
  bool found = false;
  for (const auto& p : scan.points) {
    if (p.ring != 3 || std::abs(p.time - 0.025) > 1e-6) continue;
    found = true;
    EXPECT_NEAR(p.x, (range - origin) * std::cos(turn + side) * std::cos(up) + origin * std::cos(turn), 1e-5);
    EXPECT_NEAR(p.y, (range - origin) * std::sin(turn + side) * std::cos(up) + origin * std::sin(turn), 1e-5);
    EXPECT_NEAR(p.z, (range - origin) * std::sin(up), 1e-5);
    EXPECT_FLOAT_EQ(p.intensity, 103);
  }
  EXPECT_TRUE(found);
  EXPECT_LT((r.imu[5].linearAcceleration - Eigen::Vector3d(0, 4.903325, 9.80665)).norm(), 1e-5);
  EXPECT_LT((r.imu[5].angularVelocity - Eigen::Vector3d(M_PI / 2, 0, -M_PI)).norm(), 1e-5);
}

TEST_F(Recorder, CountsWhatWasLost) {
  const MadeUpOuster sensor;
  OusterRecording out(path_, sensor.format);
  for (int packet = 0; packet < 4 * 10; ++packet) {
    if (packet != 13 && packet != 18 && packet != 23) out.addLidar(sensor.lidar(packet).data(), kNow);
    if (packet < 20 || packet > 25) out.addImu(sensor.imu(packet).data());
  }
  out.close();
  EXPECT_EQ(out.counts().scans, 10u);  // a scan with a gap is still a scan
  EXPECT_EQ(out.counts().whole, 7u);
  EXPECT_NEAR(out.counts().longestImuGap, 0.175, 1e-6);
  EXPECT_TRUE(out.counts().lostData());
  EXPECT_EQ(read().scans[3].points.size(), 48u * 3);
}

TEST_F(Recorder, StopsWhenTheSensorRestarts) {
  const MadeUpOuster sensor;
  OusterRecording out(path_, sensor.format);
  for (int packet = 200; packet < 220; ++packet)
    out.addLidar(sensor.lidar(packet).data(), kNow), out.addImu(sensor.imu(packet).data());
  EXPECT_THROW(out.addLidar(sensor.lidar(0).data(), kNow), std::runtime_error);
  out.close();
  EXPECT_EQ(read().scans.size(), 5u);  // what came before is kept
}

TEST_F(Recorder, CanBeReadIfItWasNeverFinished) {
  const MadeUpOuster sensor;
  {
    OusterRecording out(path_, sensor.format);
    for (int packet = 0; packet < 4 * 3000; ++packet) {
      out.addLidar(sensor.lidar(packet).data(), kNow);
      out.addImu(sensor.imu(packet).data());
    }
    std::filesystem::copy_file(path_, path_ + ".cut", std::filesystem::copy_options::overwrite_existing);
  }
  std::filesystem::rename(path_ + ".cut", path_);
  const Read r = read();
  EXPECT_GT(r.scans.size(), 1000u);
  EXPECT_LT(r.scans.size(), 3000u);  // the last part had not reached the disk
}

TEST_F(Recorder, SaysIfItCannotWrite) {
  EXPECT_THROW(OusterRecording(testing::TempDir() + "/no such folder/a.mcap", MadeUpOuster().format), std::runtime_error);
}
