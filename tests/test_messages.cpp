#include <gtest/gtest.h>

#include <limits>

#include "cdr_writer.hpp"
#include "lio_sam_offline/messages.hpp"
using namespace lio_sam_offline;

TEST(Messages, DecodesImu) {
  auto b = imuMessage(1573567236, 641552758);
  auto m = decodeImu(b.data(), b.size());
  EXPECT_EQ(m.stampNs, 1573567236641552758LL);
  EXPECT_DOUBLE_EQ(m.orientation.w(), 0.8);
  EXPECT_DOUBLE_EQ(m.orientation.z(), 0.6);
  EXPECT_DOUBLE_EQ(m.angularVelocity.y(), 2.0);
  EXPECT_DOUBLE_EQ(m.linearAcceleration.z(), 9.8);
}

TEST(Messages, DecodesVelodynePoints) {
  auto b = velodyneCloud(10);
  auto s = decodePointCloud2(b.data(), b.size());
  EXPECT_EQ(s.stampNs, 10000000000LL);
  ASSERT_EQ(s.points.size(), 1u);
  EXPECT_FLOAT_EQ(s.points[0].z, 3.f);
  EXPECT_FLOAT_EQ(s.points[0].intensity, 7.f);
  EXPECT_EQ(s.points[0].ring, 5);
  EXPECT_FLOAT_EQ(s.points[0].time, .05f);
}

TEST(Messages, ConvertsOusterNanosecondsAndEightBitRing) {
  std::vector<std::byte> d(24);
  poke(d, 0, 1.f);
  poke(d, 16, std::uint32_t{50000000});
  poke(d, 20, std::uint8_t{63});
  auto b = cloudMessage(1, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"t", 16, 6}, {"ring", 20, 2}}, 24, d);
  auto s = decodePointCloud2(b.data(), b.size());
  ASSERT_EQ(s.points.size(), 1u);
  EXPECT_FLOAT_EQ(s.points[0].time, .05f);
  EXPECT_EQ(s.points[0].ring, 63);
}

TEST(Messages, DropsNonFinitePoints) {
  std::vector<std::byte> d(22);
  poke(d, 0, std::numeric_limits<float>::quiet_NaN());
  auto b =
      cloudMessage(1, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"ring", 16, 4}, {"time", 18, 7}}, 22, d);
  EXPECT_TRUE(decodePointCloud2(b.data(), b.size()).points.empty());
}

TEST(Messages, CloudWithoutRingFails) {
  std::vector<std::byte> d(20);
  auto b = cloudMessage(1, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"time", 16, 7}}, 20, d);
  EXPECT_THROW(decodePointCloud2(b.data(), b.size()), std::runtime_error);
}

TEST(Messages, FieldOutsidePointFails) {
  std::vector<std::byte> d(22);
  auto b =
      cloudMessage(1, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"ring", 16, 4}, {"time", 20, 7}}, 22, d);
  EXPECT_THROW(decodePointCloud2(b.data(), b.size()), std::runtime_error);
}

// The campus sample bag is written this way.
TEST(Messages, SingleRowCloudMayLeaveRowStepZero) {
  std::vector<std::byte> d(44);
  poke(d, 22, 9.f);
  auto b =
      cloudMessage(1, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"ring", 16, 4}, {"time", 18, 7}}, 22, d, 0);
  auto s = decodePointCloud2(b.data(), b.size());
  ASSERT_EQ(s.points.size(), 2u);
  EXPECT_FLOAT_EQ(s.points[1].x, 9.f);
}

TEST(Messages, TruncatedDataFails) {
  auto i = imuMessage(1, 0);
  EXPECT_THROW(decodeImu(i.data(), 100), std::runtime_error);
  auto c = velodyneCloud(1);
  EXPECT_THROW(decodePointCloud2(c.data(), c.size() - 10), std::runtime_error);
}

TEST(Messages, DecodesNavSatFix) {
  CdrWriter w;
  w.header(3, 0, "gps").put<std::int8_t>(0).put<std::uint16_t>(1).put(42.5).put(-71.25).put(30.0);
  auto g = decodeNavSatFix(w.bytes.data(), w.bytes.size());
  EXPECT_EQ(g.stampNs, 3000000000LL);
  EXPECT_EQ(g.status, 0);
  EXPECT_DOUBLE_EQ(g.latitude, 42.5);
  EXPECT_DOUBLE_EQ(g.longitude, -71.25);
  EXPECT_DOUBLE_EQ(g.altitude, 30.0);
}

TEST(Messages, DecodesTheNavSatFixVariances) {
  CdrWriter w;
  w.header(3, 0, "gps").put<std::int8_t>(0).put<std::uint16_t>(1).put(42.5).put(-71.25).put(30.0);
  for (int i = 0; i < 9; ++i) w.put(i == 0 ? 1.5 : i == 4 ? 2.5 : i == 8 ? 9.0 : 0.0);
  const auto g = decodeNavSatFix(w.bytes.data(), w.bytes.size());
  EXPECT_DOUBLE_EQ(g.varianceEast, 1.5);
  EXPECT_DOUBLE_EQ(g.varianceNorth, 2.5);
  EXPECT_DOUBLE_EQ(g.varianceUp, 9.0);
}

// A ring or a time that no lidar could give would overflow what it is kept in.
TEST(Messages, DropsPointsWithImpossibleRingsAndTimes) {
  const auto cloud = [](float ring, float time) {
    std::vector<std::byte> d(24);
    poke(d, 0, 1.f), poke(d, 16, ring), poke(d, 20, time);
    return cloudMessage(1, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"ring", 16, 7}, {"time", 20, 7}}, 24,
                        d);
  };
  const auto points = [](const std::vector<std::byte>& b) { return decodePointCloud2(b.data(), b.size()).points.size(); };
  EXPECT_EQ(points(cloud(5, 0.05f)), 1u);
  EXPECT_EQ(points(cloud(1e9f, 0.05f)), 0u);
  EXPECT_EQ(points(cloud(-3, 0.05f)), 0u);
  EXPECT_EQ(points(cloud(std::numeric_limits<float>::quiet_NaN(), 0.05f)), 0u);
  EXPECT_EQ(points(cloud(5, 1e30f)), 0u);
  EXPECT_EQ(points(cloud(5, std::numeric_limits<float>::quiet_NaN())), 0u);
}
