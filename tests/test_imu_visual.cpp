// IMU visual: the IMU's rotation solved from a recording: up from standing still, forward from pulling away.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <random>

#include "bag_writer.hpp"
#include "imu_solve.hpp"
#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/imu.hpp"

using namespace lio_sam_offline;

namespace {

// An IMU turned by `turn` (its columns are the IMU's axes in the vehicle's), read at 100 Hz: still, then pulling away.
std::vector<ImuSample> drive(const Eigen::Matrix3d& turn, double stillFor = 3, double pullFor = 2) {
  std::mt19937 random(7);
  std::uniform_real_distribution<double> noise(-0.02, 0.02);
  std::vector<ImuSample> out;
  const int still = int(stillFor * 100), all = int((stillFor + pullFor) * 100);
  for (int i = 0; i < all; ++i) {
    ImuSample s;
    s.stampNs = 1'000'000'000'000LL + std::int64_t(i) * 10'000'000;
    const Eigen::Vector3d inVehicle(i < still ? 0.0 : 1.5, 0, 9.81);
    s.linearAcceleration = turn.transpose() * inVehicle + Eigen::Vector3d(noise(random), noise(random), noise(random));
    s.angularVelocity = turn.transpose() * Eigen::Vector3d(0, 0, i < still ? 0.0 : 0.2);  // turning left
    out.push_back(s);
  }
  return out;
}

// x left, y up, z forward: a right-handed IMU on its side.
Eigen::Matrix3d turnedMount() {
  Eigen::Matrix3d t;
  t.col(0) = Eigen::Vector3d(0, 1, 0);
  t.col(1) = Eigen::Vector3d(0, 0, 1);
  t.col(2) = Eigen::Vector3d(1, 0, 0);
  EXPECT_NEAR(t.determinant(), 1, 1e-12);
  return t;
}

SolvedMounting solve(const ImuTrace& t) {
  const ImuStretch still = findStill(t);
  return solveMounting(t, still, findPullingAway(t, still));
}

}  // namespace

TEST(ImuVisual, SolvesAnIdentityMount) {
  const auto s = solve(traceOf(drive(Eigen::Matrix3d::Identity()), false, 9.81));
  ASSERT_EQ(s.problem, "");
  EXPECT_TRUE(s.rot.isApprox(Eigen::Matrix3d::Identity(), 1e-2)) << s.rot;
  EXPECT_TRUE(s.rpy.isApprox(s.rot.transpose()));
  EXPECT_TRUE(s.canRound);
  EXPECT_EQ(s.roundedRot, Eigen::Matrix3d::Identity());
  EXPECT_LT(s.roundingOff, 2);
}

TEST(ImuVisual, SolvesATurnedMount) {
  const auto s = solve(traceOf(drive(turnedMount()), false, 9.81));
  ASSERT_EQ(s.problem, "");
  ASSERT_TRUE(s.canRound);
  EXPECT_EQ(s.roundedRot, turnedMount());
  const Eigen::Vector3d atRest = turnedMount().transpose() * Eigen::Vector3d(0, 0, 9.81);
  EXPECT_TRUE((s.rot * atRest).isApprox(Eigen::Vector3d(0, 0, 9.81), 1e-2)) << (s.rot * atRest).transpose();
  // What mapping does with it: the reading at rest points up in the lidar's axes.
  Config config;
  config.extrinsicRot = s.roundedRot;
  config.extrinsicRPY = s.roundedRot.transpose();
  ImuSample raw;
  raw.linearAcceleration = atRest;
  EXPECT_NEAR(toLidarFrame(raw, config).linearAcceleration.z(), 9.81, 1e-9);
}

TEST(ImuVisual, FindsTheStretches) {
  const auto t = traceOf(drive(turnedMount()), false, 9.81);
  const ImuStretch still = findStill(t), away = findPullingAway(t, still);
  ASSERT_FALSE(still.empty());
  EXPECT_LE(t.seconds[still.to - 1], 3.0);
  ASSERT_FALSE(away.empty());
  EXPECT_GE(t.seconds[away.from], 3.0);
}

TEST(ImuVisual, ReadsGAsAcceleration) {
  ImuSample s;
  s.linearAcceleration = Eigen::Vector3d(0, 0, 1);
  const auto t = traceOf({s}, true, 9.8);
  ASSERT_EQ(t.acceleration.size(), 1u);
  EXPECT_EQ(t.acceleration[0], Eigen::Vector3d(0, 0, 9.8));
  EXPECT_EQ(t.seconds[0], 0);
}

TEST(ImuVisual, SaysWhenItNeverMoves) {
  const auto t = traceOf(drive(turnedMount(), 5, 0), false, 9.81);
  const ImuStretch still = findStill(t);
  EXPECT_TRUE(findPullingAway(t, still).empty());
  EXPECT_NE(solveMounting(t, still, {}).problem.find("no push"), std::string::npos);
}

TEST(ImuVisual, ReadsTheRecording) {
  const auto path = (std::filesystem::temp_directory_path() / "lio_imu_visual.mcap").string();
  const auto samples = drive(turnedMount());
  writeBag(path, {}, samples);
  const auto t = readImuTrace(path, "/imu", false, 9.81);
  ASSERT_EQ(t.acceleration.size(), samples.size());
  EXPECT_EQ(t.seconds.front(), 0);
  EXPECT_TRUE(t.acceleration[10].isApprox(samples[10].linearAcceleration));
  ASSERT_EQ(t.angularVelocity.size(), samples.size());
  EXPECT_TRUE(t.angularVelocity.back().isApprox(samples.back().angularVelocity));
  const auto second = readImuTrace(path, "/imu", false, 9.81, 1);
  EXPECT_NEAR(double(second.acceleration.size()), 100, 2);
  std::filesystem::remove(path);
}

TEST(ImuVisual, RoundsWithoutMinusZero) {
  const auto s = solve(traceOf(drive(turnedMount()), false, 9.81));
  for (int i = 0; i < 9; ++i) {
    const double v = s.roundedRot(i / 3, i % 3);
    EXPECT_TRUE(v == 0 || v == 1 || v == -1) << v;
    if (v == 0) {
      EXPECT_FALSE(std::signbit(v)) << i;
    }
  }
}
