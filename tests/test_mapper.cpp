#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>

#include "lio_sam_offline/map_io.hpp"
#include "../src/platform.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

Config mapperConfig() {
  Config c = boxConfig();
  c.imuAccNoise = 0.1f;
  c.imuGyrNoise = 0.01f;
  c.imuAccBiasN = 1e-3f;
  c.imuGyrBiasN = 1e-4f;
  c.imuRPYWeight = 0;
  return c;
}

// 0.5 m/s along y for `scans` scans at 10 Hz, with IMU data from 0.1 s before to 0.1 s after.
void feed(Mapper& m, int scans) {
  int next = 0;
  for (int i = -50; i <= scans * 50 + 50; ++i) {
    const double t = 100 + i * 0.002;
    if (next < scans && t >= 100 + 0.1 * next) m.addScan(boxScan(100 + 0.1 * next, 0, 0.05 * next, 0, {0, 0.5})), ++next;
    auto s = imuAt(t);
    s.linearAcceleration.z() = 9.80511;
    m.addImu(s);
  }
  m.finish();
}

struct TempDir {
  fs::path path = fs::temp_directory_path() / ("lio_mapper_" + std::to_string(lio_sam_offline::platform::processId()));
  ~TempDir() { fs::remove_all(path); }
};

}  // namespace

TEST(Mapper, MapsEveryScanAndFollowsMotion) {
  Mapper m(mapperConfig());
  feed(m, 20);
  EXPECT_EQ(m.mapped(), 20u);
  EXPECT_EQ(m.skipped(), 0u);
  ASSERT_GE(m.keyframes().size(), 3u);
  const auto& last = m.keyframes().back();
  EXPECT_NEAR(last.pose.y, 0.5 * (last.stampNs / 1e9 - 100), 0.05);
}
TEST(Mapper, MapStaysSharpAtSpeed) {  // from rest to 2 m/s along y; the walls at x = +-10 are then crossed at an angle
  Mapper m(mapperConfig());
  const auto speed = [](double t) { return std::clamp(t - 0.5, 0.0, 2.0); };
  const auto travelled = [](double t) { return t < 0.5 ? 0 : t < 2.5 ? (t - 0.5) * (t - 0.5) / 2 : 2 + 2 * (t - 2.5); };
  int next = 0;
  for (int i = -50; i <= 40 * 50 + 50; ++i) {
    const double t = i * 0.002;
    if (next < 40 && t >= 0.1 * next) {
      const double at = 0.1 * next++;
      m.addScan(boxScan(100 + at, 0, -3 + travelled(at), 0, {0, (travelled(at + 0.1) - travelled(at)) / 0.1}));
    }
    auto s = imuAt(100 + t);
    s.linearAcceleration = {0, speed(t + 0.001) > speed(t - 0.001) ? 1.0 : 0.0, 9.80511};
    m.addImu(s);
  }
  m.finish();
  ASSERT_EQ(m.mapped(), 40u);
  const auto& last = m.keyframes().back();
  EXPECT_NEAR(last.pose.y, travelled(last.stampNs / 1e9 - 100), 0.03);
  double worst = 0;
  std::size_t off = 0, walls = 0;
  for (const auto& p : m.globalMap()) {  // the box's end walls, y = +-6, as seen from the start at y = -3
    if (std::abs(p.x) > 9 || std::abs(p.z) > 0.8 || std::hypot(p.x - 5, p.y - 5) < 0.8) continue;
    const double miss = std::min(std::abs(p.y - 9), std::abs(p.y + 3));
    worst = std::max(worst, miss), ++walls, off += miss > 0.05;
  }
  ASSERT_GT(walls, 500u);
  EXPECT_LT(double(off) / double(walls), 0.02) << "worst " << worst << " m";
}
TEST(Mapper, CountsScansWithoutImuAsSkipped) {
  Mapper m(mapperConfig());
  m.addScan(boxScan(100, 0, 0));
  m.finish();
  EXPECT_EQ(m.mapped(), 0u);
  EXPECT_EQ(m.skipped(), 1u);
}
TEST(Mapper, IsRepeatable) {
  Mapper a(mapperConfig()), b(mapperConfig());
  feed(a, 10);
  feed(b, 10);
  const auto x = a.globalMap(), y = b.globalMap();
  ASSERT_GT(x.size(), 0u);
  ASSERT_EQ(x.size(), y.size());
  for (std::size_t i = 0; i < x.size(); ++i) ASSERT_TRUE(x[i].x == y[i].x && x[i].y == y[i].y && x[i].z == y[i].z);
}
TEST(Mapper, SavesFolderThatOpensAgain) {
  TempDir dir;
  Mapper m(mapperConfig());
  feed(m, 10);
  saveMapFolder(dir.path.string(), m);
  const auto map = openMap(dir.path.string());
  EXPECT_EQ(map.cloud->size(), m.globalMap().size());
  ASSERT_EQ(map.trajectory.size(), m.keyframes().size());
  EXPECT_NEAR(map.trajectory.back().time, m.keyframes().back().stampNs / 1e9, 1e-6);
  EXPECT_FLOAT_EQ(map.trajectory.back().position.y(), m.keyframes().back().pose.y);
  ASSERT_EQ(map.sizes.size(), m.keyframes().size());
  const auto last = sightingOf(map, map.cloud->size() - 1);
  EXPECT_EQ(last.keyframe, m.keyframes().size() - 1);
  EXPECT_LT((last.local - m.keyframes().back().surfaces->back().getVector3fMap().cast<double>()).norm(), 1e-4);
}
TEST(Mapper, NeverOverwritesResults) {
  TempDir dir;
  fs::create_directories(dir.path);
  EXPECT_NO_THROW(checkOutputFolder(dir.path.string()));
  std::ofstream(dir.path / "notes.txt") << "keep";
  EXPECT_THROW(checkOutputFolder(dir.path.string()), std::runtime_error);
  Mapper m(mapperConfig());
  feed(m, 2);
  EXPECT_THROW(saveMapFolder(dir.path.string(), m), std::runtime_error);
  EXPECT_FALSE(fs::exists(dir.path / "GlobalMap.pcd"));
}
TEST(Mapper, RefusesToSaveAnEmptyMap) {
  TempDir dir;
  EXPECT_THROW(saveMapFolder(dir.path.string(), Mapper(mapperConfig())), std::runtime_error);
}
TEST(Mapper, PreviewThinsTheMapEvenly) {
  Mapper m(mapperConfig());
  EXPECT_TRUE(previewCloud(m, 100)->empty());
  feed(m, 10);
  const auto all = m.globalMap();
  EXPECT_EQ(previewCloud(m, all.size())->size(), all.size());
  const auto some = previewCloud(m, 1000);
  EXPECT_GT(some->size(), 500u);
  EXPECT_LE(some->size(), 1000u);
  EXPECT_EQ(some->front().x, all.front().x);
}
TEST(Mapper, MapOfNothingIsAnError) { EXPECT_THROW(toMap(Mapper(mapperConfig())), std::runtime_error); }
