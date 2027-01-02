// What a data file holds, and where it disagrees with the settings: ROSTOPICS.md.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "bag_formats.hpp"
#include "cdr_writer.hpp"
#include "lio_sam_offline/config.hpp"
#include "ros_topics.hpp"

using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

struct Folder {
  fs::path dir = fs::temp_directory_path() / ("lio_ros_topics_" + std::to_string(::getpid()));
  Folder() {
    fs::remove_all(dir);
    fs::create_directories(dir);
  }
  ~Folder() { fs::remove_all(dir); }
  std::string at(const std::string& name) const { return (dir / name).string(); }
};

// A scan laid out as `rows` by `columns`, Velodyne fields, ring = row, 0.1 s from the first point to the last.
std::vector<std::byte> organizedCloud(std::int32_t sec, std::uint32_t rows, std::uint32_t columns) {
  const std::uint32_t step = 22, n = rows * columns;
  std::vector<std::byte> d(std::size_t(step) * n);
  for (std::uint32_t i = 0; i < n; ++i) {
    const std::size_t at = std::size_t(i) * step;
    poke(d, at, 10.f + float(i % columns));
    poke(d, at + 4, 1.f);
    poke(d, at + 8, float(i / columns));
    poke(d, at + 12, 7.f);
    poke<std::uint16_t>(d, at + 16, std::uint16_t(i / columns));
    poke(d, at + 18, 0.1f * float(i) / float(n - 1));
  }
  CdrWriter w;
  w.header(sec, 0, "lidar").put<std::uint32_t>(rows).put<std::uint32_t>(columns);
  const std::vector<Field> fields = {{"x", 0, 7},          {"y", 4, 7},     {"z", 8, 7},
                                     {"intensity", 12, 7}, {"ring", 16, 4}, {"time", 18, 7}};
  w.put<std::uint32_t>(fields.size());
  for (auto& f : fields) w.str(f.name).put(f.offset).put(f.type).put<std::uint32_t>(1);
  w.put<std::uint8_t>(0).put(step).put<std::uint32_t>(step * columns);
  w.put<std::uint32_t>(d.size()).raw(d.data(), d.size()).put<std::uint8_t>(1);
  return w.bytes;
}

// 10 s: scans of 4 by 16 at 10 Hz on /points, IMU at 20 Hz on /imu and at 200 Hz on /imu_fast.
std::vector<RawMessage> recording() {
  std::vector<RawMessage> out;
  constexpr std::int64_t s = 1000000000;
  for (int i = 0; i < 2000; ++i) {
    const std::int64_t t = s + i * s / 200;
    out.push_back({"/imu_fast", "sensor_msgs/msg/Imu", t, imuMessage(std::int32_t(t / s), std::uint32_t(t % s))});
    if (i % 10 == 0) out.push_back({"/imu", "sensor_msgs/msg/Imu", t, imuMessage(std::int32_t(t / s), std::uint32_t(t % s))});
    if (i % 20 == 0) out.push_back({"/points", "sensor_msgs/msg/PointCloud2", t, organizedCloud(std::int32_t(t / s), 4, 16)});
  }
  return out;
}

Config settingsFor(const std::string& imu, int rows, int columns) {
  Config c;
  c.sensor = SensorType::Velodyne;
  c.pointCloudTopic = "/points";
  c.imuTopic = imu;
  c.N_SCAN = rows;
  c.Horizon_SCAN = columns;
  return c;
}

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

}  // namespace

TEST(RosTopics, ListsEveryTopicWithItsRate) {
  Folder f;
  writeDb3(f.at("run.db3"), recording());
  const std::string said = describeDataFile(f.at("run.db3"));
  EXPECT_TRUE(has(said, "# run.db3")) << said;
  EXPECT_TRUE(has(said, "| `/imu_fast` | sensor_msgs/msg/Imu | 2000 | 200 Hz |")) << said;
  EXPECT_TRUE(has(said, "| `/imu` | sensor_msgs/msg/Imu | 200 | 20 Hz |")) << said;
  EXPECT_TRUE(has(said, "| `/points` | sensor_msgs/msg/PointCloud2 | 100 | 10 Hz |")) << said;
  EXPECT_FALSE(has(said, "Conflicts with the settings")) << said;  // none given
}

TEST(RosTopics, DescribesTheFirstScanAndImu) {
  Folder f;
  writeDb3(f.at("run.db3"), recording());
  const std::string said = describeDataFile(f.at("run.db3"));
  EXPECT_TRUE(has(said, "4 rows by 16 columns")) << said;
  EXPECT_TRUE(has(said, "fields x, y, z, intensity, ring, time")) << said;
  EXPECT_TRUE(has(said, "rings 0 to 3")) << said;
  EXPECT_TRUE(has(said, "one scan spans 0.100 s")) << said;
  EXPECT_TRUE(has(said, "has an orientation")) << said;
  EXPECT_TRUE(has(said, "reads in m/s²")) << said;
}

TEST(RosTopics, NamesEachConflictWithWhatToSet) {
  Folder f;
  writeDb3(f.at("run.db3"), recording());
  Config missing = settingsFor("/imu_correct", 64, 512);
  std::string said = describeDataFile(f.at("run.db3"), &missing);
  EXPECT_TRUE(has(said, "## Conflicts with the settings")) << said;
  EXPECT_TRUE(has(said, "imuTopic `/imu_correct` is not in the file; it has `/imu`, `/imu_fast`")) << said;
  EXPECT_TRUE(has(said, "N_SCAN is 64, but the scans have 4 rows: set N_SCAN: 4")) << said;
  EXPECT_TRUE(has(said, "Horizon_SCAN is 512, but the scans have 16 columns: set Horizon_SCAN: 16")) << said;

  Config slow = settingsFor("/imu", 4, 16);
  said = describeDataFile(f.at("run.db3"), &slow);
  EXPECT_TRUE(has(said, "`/imu` is at 20 Hz")) << said;
  EXPECT_TRUE(has(said, "`/imu_fast` (200 Hz)")) << said;
  EXPECT_FALSE(has(said, "N_SCAN is")) << said;
}

TEST(RosTopics, SaysWhenThereIsNoConflict) {
  Folder f;
  auto only = recording();
  only.erase(std::remove_if(only.begin(), only.end(), [](const RawMessage& m) { return m.topic == "/imu"; }), only.end());
  writeDb3(f.at("run.db3"), only);
  Config good = settingsFor("/imu_fast", 4, 16);
  const std::string said = describeDataFile(f.at("run.db3"), &good);
  EXPECT_TRUE(has(said, "## Conflicts with the settings\n\nNone found.")) << said;
}

TEST(RosTopics, WritesTheFileInTheFolder) {
  Folder f;
  writeDb3(f.at("run.db3"), recording());
  const std::string written = writeRosTopics(f.at("run.db3"), nullptr, f.at("out"));
  EXPECT_EQ(written, f.at("out/ROSTOPICS.md"));
  std::ifstream in(written);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_EQ(text.str(), describeDataFile(f.at("run.db3")));
}
