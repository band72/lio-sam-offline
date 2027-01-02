// What a data file holds, and where it disagrees with the settings: ROSTOPICS.md.
#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "../src/platform.hpp"
#include "bag_formats.hpp"
#include "bag_writer.hpp"
#include "cdr_writer.hpp"
#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/las.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "ros_topics.hpp"
#include "sensors.hpp"
#include "shell.hpp"
#include "synthetic.hpp"

using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

struct Folder {
  fs::path dir = fs::temp_directory_path() / ("lio_ros_topics_" + std::to_string(platform::processId()));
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

Map tenPoints() {
  Map map;
  map.cloud.reset(new MapCloud);
  for (int i = 0; i < 10; ++i) {
    pcl::PointXYZI p;
    p.x = float(i), p.y = float(2 * i), p.z = 1.5f, p.intensity = float(10 * i);
    map.cloud->push_back(p);
  }
  map.origin = Eigen::Vector3d(436500, 3352200, 0);
  map.epsg = 32617;
  return map;
}

// A pcap of UDP packets over Ethernet: each to `port` at `seconds`.
void writePcap(const std::string& path, const std::vector<std::pair<double, std::uint16_t>>& packets) {
  std::ofstream out(path, std::ios::binary);
  const auto put32 = [&](std::uint32_t v) { out.write(reinterpret_cast<const char*>(&v), 4); };
  const auto put16 = [&](std::uint16_t v) { out.write(reinterpret_cast<const char*>(&v), 2); };
  put32(0xa1b2c3d4), put16(2), put16(4), put32(0), put32(0), put32(65535), put32(1);
  for (const auto& [seconds, port] : packets) {
    std::vector<unsigned char> p(14 + 20 + 8 + 16, 0);
    p[12] = 0x08, p[13] = 0x00;           // IPv4
    p[14] = 0x45, p[14 + 9] = 17;         // 20 bytes of header; UDP
    p[34 + 2] = std::uint8_t(port >> 8);  // destination port, big-endian
    p[34 + 3] = std::uint8_t(port & 0xff);
    put32(std::uint32_t(seconds)), put32(std::uint32_t(std::lround((seconds - std::floor(seconds)) * 1e6)));
    put32(std::uint32_t(p.size())), put32(std::uint32_t(p.size()));
    out.write(reinterpret_cast<const char*>(p.data()), std::streamsize(p.size()));
  }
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

TEST(RosTopics, WantsAnImuOf200HzOrMore) {
  Folder f;
  std::vector<RawMessage> messages;
  constexpr std::int64_t s = 1000000000;
  for (int i = 0; i < 2000; ++i) {  // 199.8 Hz
    const std::int64_t t = s + i * s * 1001 / 200000;
    messages.push_back({"/imu", "sensor_msgs/msg/Imu", t, imuMessage(std::int32_t(t / s), std::uint32_t(t % s))});
    if (i % 2 == 0)
      messages.push_back({"/half", "sensor_msgs/msg/Imu", t, imuMessage(std::int32_t(t / s), std::uint32_t(t % s))});
    if (i == 0) messages.push_back({"/log", "rosgraph_msgs/msg/Log", t, std::vector<std::byte>(8)});
    if (i % 20 == 0)
      messages.push_back({"/points", "sensor_msgs/msg/PointCloud2", t, organizedCloud(std::int32_t(t / s), 4, 16)});
  }
  writeDb3(f.at("run.db3"), messages);
  Config half = settingsFor("/half", 4, 16);
  std::string said = describeDataFile(f.at("run.db3"), &half);
  EXPECT_TRUE(has(said, "| `/imu` | sensor_msgs/msg/Imu | 2000 | 200 Hz |")) << said;  // what rounds to 200 Hz is 200 Hz
  EXPECT_TRUE(has(said, "| `/points` | sensor_msgs/msg/PointCloud2 | 100 | 10 Hz |")) << said;
  EXPECT_TRUE(has(said, "| `/log` | rosgraph_msgs/msg/Log | 1 |  |")) << said;
  EXPECT_TRUE(has(said, "`/half` is at 100 Hz, and LIO-SAM wants 200 Hz or more; faster: `/imu` (200 Hz)")) << said;
  Config fast = settingsFor("/imu", 4, 16);
  EXPECT_FALSE(has(describeDataFile(f.at("run.db3"), &fast), "LIO-SAM wants")) << said;

  // Without a fast enough IMU in the file, the recording itself falls short.
  messages.erase(std::remove_if(messages.begin(), messages.end(), [](const RawMessage& m) { return m.topic == "/imu"; }),
                 messages.end());
  writeDb3(f.at("slow.db3"), messages);
  said = describeDataFile(f.at("slow.db3"), &half);
  EXPECT_TRUE(has(said,
                  "`/half` is at 100 Hz, and LIO-SAM wants 200 Hz or more; no IMU topic in the file is that fast: "
                  "record the IMU at 200 Hz or more"))
      << said;
}

namespace {

// livox_ros_driver2/msg/CustomMsg with three points, and the driver's own frame name.
std::vector<std::byte> livoxScan(std::int32_t sec) {
  CdrWriter w;
  w.header(sec, 0, "livox_frame").put<std::uint64_t>(std::uint64_t(sec) * 1000000000).put<std::uint32_t>(3);
  for (int i = 0; i < 4; ++i) w.put<std::uint8_t>(i);
  w.put<std::uint32_t>(3);
  for (std::uint32_t i = 0; i < 3; ++i)
    w.put<std::uint32_t>(i * 1000000)
        .put(1.f + i)
        .put(2.f)
        .put(3.f)
        .put<std::uint8_t>(77)
        .put<std::uint8_t>(0)
        .put<std::uint8_t>(i);
  return w.bytes;
}

// An IMU reading with this orientation and first orientation covariance; -1 says it has none (REP 145).
std::vector<std::byte> imuWith(std::int64_t t, const std::array<double, 4>& xyzw, double covariance) {
  CdrWriter w;
  w.header(std::int32_t(t / 1000000000), std::uint32_t(t % 1000000000), "imu");
  for (double q : xyzw) w.put(q);
  w.put(covariance);
  for (int i = 1; i < 9; ++i) w.put(0.0);
  for (double v : {0.0, 0.0, 0.0}) w.put(v);
  for (int i = 0; i < 9; ++i) w.put(0.0);
  for (double v : {0.0, 0.0, 9.8}) w.put(v);
  for (int i = 0; i < 9; ++i) w.put(0.0);
  return w.bytes;
}

std::vector<RawMessage> imuAt200Hz(std::int64_t from, std::int64_t to) {
  std::vector<RawMessage> out;
  for (std::int64_t t = from; t < to; t += 5000000)
    out.push_back({"/imu", "sensor_msgs/msg/Imu", t, imuMessage(std::int32_t(t / 1000000000), std::uint32_t(t % 1000000000))});
  return out;
}

}  // namespace

TEST(RosTopics, InventsNoLayoutForALivoxScan) {
  Folder f;
  constexpr std::int64_t s = 1000000000;
  auto messages = imuAt200Hz(s, 4 * s);
  for (int i = 1; i < 4; ++i) messages.push_back({"/livox/lidar", "livox_ros_driver2/msg/CustomMsg", i * s, livoxScan(i)});
  writeDb3(f.at("livox.db3"), messages);
  Config c = presetConfig("livox/mid360");
  c.pointCloudTopic = "/livox/lidar", c.imuTopic = "/imu";
  const std::string said = describeDataFile(f.at("livox.db3"), &c);
  EXPECT_FALSE(has(said, "rows by")) << said;
  EXPECT_FALSE(has(said, "N_SCAN is")) << said;
  EXPECT_FALSE(has(said, "Horizon_SCAN is")) << said;
  EXPECT_FALSE(has(said, "fields")) << said;
  EXPECT_TRUE(has(said, "rings 0 to 2")) << said;
}

TEST(RosTopics, JudgesAnImuByItsOwnReadings) {
  Folder f;
  constexpr std::int64_t s = 1000000000;
  auto messages = imuAt200Hz(s + s / 2, 21 * s);  // starts half a second after the rest
  messages.push_back({"/tf", "tf2_msgs/msg/TFMessage", s, std::vector<std::byte>(8)});
  for (int i = 0; i < 200; ++i)
    messages.push_back(
        {"/points", "sensor_msgs/msg/PointCloud2", s + i * s / 10, organizedCloud(std::int32_t(1 + i / 10), 4, 16)});
  writeDb3(f.at("late.db3"), messages);
  Config c = settingsFor("/imu", 4, 16);
  const std::string said = describeDataFile(f.at("late.db3"), &c);
  EXPECT_TRUE(has(said, "| `/imu` | sensor_msgs/msg/Imu | 3900 | 200 Hz |")) << said;
  EXPECT_FALSE(has(said, "LIO-SAM wants")) << said;
}

TEST(RosTopics, ReadingsThatComeInPairsCountAsTheyCome) {
  Folder f;  // as a MicroStrain filter sends them: two 0.1 ms apart, every 100 ms, so 20 a second
  constexpr std::int64_t s = 1000000000;
  std::vector<RawMessage> messages;
  for (std::int64_t t = s; t < 11 * s; t += s / 10)
    for (std::int64_t u : {t, t + 100000})
      messages.push_back({"/imu", "sensor_msgs/msg/Imu", u, imuMessage(std::int32_t(u / s), std::uint32_t(u % s))});
  writeDb3(f.at("pairs.db3"), messages);
  const std::string said = describeDataFile(f.at("pairs.db3"));
  EXPECT_TRUE(has(said, "| `/imu` | sensor_msgs/msg/Imu | 200 | 20 Hz |")) << said;
}

TEST(RosTopics, SaysWhenTheLidarIsRawPackets) {
  Folder f;
  constexpr std::int64_t s = 1000000000;
  auto messages = imuAt200Hz(s, 3 * s);
  for (int i = 1; i < 3; ++i)
    messages.push_back({"/velodyne_packets", "velodyne_msgs/msg/VelodyneScan", i * s, std::vector<std::byte>(16)});
  writeDb3(f.at("packets.db3"), messages);
  Config c = settingsFor("/imu", 16, 1800);
  c.pointCloudTopic = "/velodyne_packets";
  std::string said = describeDataFile(f.at("packets.db3"), &c);
  EXPECT_TRUE(has(said,
                  "pointCloudTopic `/velodyne_packets` holds the scanner's raw packets, which must be turned into point "
                  "clouds first"))
      << said;
  c.pointCloudTopic = "/points";
  said = describeDataFile(f.at("packets.db3"), &c);
  EXPECT_TRUE(has(said,
                  "it has no point clouds, only raw packets on `/velodyne_packets`, which must be turned into point "
                  "clouds first"))
      << said;
}

TEST(RosTopics, AnImuThatLeavesOrientationEmptyHasNone) {
  Folder f;
  constexpr std::int64_t s = 1000000000;
  for (const double covariance : {-1.0, 0.0}) {  // said so; or just the identity every time
    std::vector<RawMessage> messages;
    for (std::int64_t t = s; t < 2 * s; t += 5000000)
      messages.push_back({"/imu", "sensor_msgs/msg/Imu", t, imuWith(t, {0, 0, 0, 1}, covariance)});
    writeDb3(f.at("empty.db3"), messages);
    Config c = settingsFor("/imu", 4, 16);
    const std::string said = describeDataFile(f.at("empty.db3"), &c);
    EXPECT_TRUE(has(said, "has no orientation")) << said;
    EXPECT_TRUE(has(said, "imuHasOrientation is true, but `/imu` has no orientation")) << said;
    fs::remove(f.at("empty.db3"));
  }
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
  EXPECT_EQ(fs::path(written), fs::path(f.at("out")) / "ROSTOPICS.md");
  std::ifstream in(written);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_EQ(text.str(), describeDataFile(f.at("run.db3")));
}

TEST(RosTopics, DescribesALasHeader) {
  Folder f;
  exportLas(tenPoints(), f.at("map.las"));
  const std::string said = describeDataFile(f.at("map.las"));
  EXPECT_TRUE(has(said, "# map.las")) << said;
  EXPECT_TRUE(has(said, "A LAS file, version 1.")) << said;
  EXPECT_TRUE(has(said, "| Points | 10 |")) << said;
  EXPECT_TRUE(has(said, "| Point format |")) << said;
  EXPECT_TRUE(has(said, "| Compressed (LAZ) | no |")) << said;
  EXPECT_TRUE(has(said, "| Scale |")) << said;
  EXPECT_TRUE(has(said, "| Lowest |")) << said;
  EXPECT_TRUE(has(said, "No topics: a finished cloud, not a recording.")) << said;
}

TEST(RosTopics, DescribesAPlyAndAPcdHeader) {
  Folder f;
  exportMap(tenPoints(), f.at("map.ply"));
  exportMap(tenPoints(), f.at("map.pcd"));
  const std::string ply = describeDataFile(f.at("map.ply")), pcd = describeDataFile(f.at("map.pcd"));
  EXPECT_TRUE(has(ply, "A PLY file, binary_little_endian")) << ply;
  EXPECT_TRUE(has(ply, "- vertex: 10, with x")) << ply;
  EXPECT_TRUE(has(ply, "No topics")) << ply;
  EXPECT_TRUE(has(pcd, "A PCD file")) << pcd;
  EXPECT_TRUE(has(pcd, "| POINTS | 10 |")) << pcd;
  EXPECT_TRUE(has(pcd, "| FIELDS | x y z")) << pcd;
}

TEST(RosTopics, DescribesAPcap) {
  Folder f;
  writePcap(f.at("drive.pcap"), {{100.0, 7502}, {100.05, 7502}, {100.1, 7502}, {100.1, 7503}});
  const std::string said = describeDataFile(f.at("drive.pcap"));
  EXPECT_TRUE(has(said, "A pcap file: 4 packets over 0.1 s")) << said;
  EXPECT_TRUE(has(said, "| 7502 | 3 | Ouster lidar |")) << said;
  EXPECT_TRUE(has(said, "| 7503 | 1 | Ouster IMU |")) << said;
  EXPECT_TRUE(has(said, "cannot make a map from a pcap")) << said;
}

TEST(RosTopics, RefusesWhatItCannotRead) {
  Folder f;
  std::ofstream(f.at("empty.bag")).close();
  std::ofstream(f.at("notes.txt")) << "hello";
  std::ofstream(f.at("short.pcap")) << "ab";
  EXPECT_THROW(describeDataFile(f.at("empty.bag")), std::runtime_error);
  EXPECT_THROW(describeDataFile(f.at("short.pcap")), std::runtime_error);
  try {
    describeDataFile(f.at("notes.txt"));
    FAIL() << "no error";
  } catch (const std::runtime_error& e) {
    EXPECT_TRUE(has(e.what(), "notes.txt: not a file this reads")) << e.what();
  }
}

namespace {

std::string contentsOf(const std::string& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

int run(const std::string& arguments, const std::string& said) {
  return test_shell::run("\"" LIO_SAM_PROGRAM "\" " + arguments + " > \"" + said + "\" 2>&1");
}

}  // namespace

TEST(RosTopicsCommandLine, WritesTheReport) {
  Folder f;
  std::vector<LidarScan> scans;
  std::vector<ImuSample> imu;
  const double start = 100;
  for (int i = 0; i < 40; ++i) scans.push_back(boxScan(start + 0.1 * i, 0, 0.05 * i - 1, 0, {0, 0.5}));
  for (int i = -50; i <= 40 * 50 + 50; ++i) imu.push_back(imuAt(start + i * 0.002)), imu.back().linearAcceleration.z() = 9.80511;
  writeBag(f.at("box.mcap"), scans, imu);
  std::ofstream(f.at("box.yaml")) << "/**:\n  ros__parameters:\n    pointCloudTopic: /points\n    imuTopic: /imu\n"
                                     "    sensor: velodyne\n    N_SCAN: 16\n    Horizon_SCAN: 1800\n    lidarMinRange: 1.0\n";
  std::ofstream(f.at("notes.txt")) << "hello";
  const std::string said = f.at("said.txt");

  ASSERT_EQ(run("topics \"" + f.at("box.mcap") + "\" --out \"" + f.at("plain") + "\"", said), 0) << contentsOf(said);
  const std::string plain = contentsOf(f.at("plain/ROSTOPICS.md"));
  EXPECT_TRUE(has(plain, "## Topics")) << plain;
  EXPECT_FALSE(has(plain, "Conflicts")) << plain;
  EXPECT_TRUE(has(contentsOf(said), "ROSTOPICS.md")) << contentsOf(said);

  ASSERT_EQ(
      run("topics \"" + f.at("box.mcap") + "\" --config \"" + f.at("box.yaml") + "\" --out \"" + f.at("checked") + "\"", said), 0)
      << contentsOf(said);
  EXPECT_TRUE(has(contentsOf(f.at("checked/ROSTOPICS.md")), "## Conflicts with the settings"));

  EXPECT_NE(run("topics \"" + f.at("notes.txt") + "\" --out \"" + f.at("none") + "\"", said), 0);
  EXPECT_TRUE(has(contentsOf(said), "not a file this reads")) << contentsOf(said);

  // A run keeps the report of its recording and settings in the map folder.
  ASSERT_EQ(run("process \"" + f.at("box.mcap") + "\" --config \"" + f.at("box.yaml") + "\" --out \"" + f.at("map") + "\"", said),
            0)
      << contentsOf(said);
  const std::string kept = contentsOf(f.at("map/ROSTOPICS.md"));
  EXPECT_TRUE(has(kept, "# box.mcap")) << kept;
  EXPECT_TRUE(has(kept, "## Conflicts with the settings")) << kept;
  // And the settings it used, by sensor (plugins/report-config).
  const std::string settings = contentsOf(f.at("map/RUN-Config.md"));
  EXPECT_TRUE(has(settings, "## Lidar")) << settings;
  EXPECT_TRUE(has(settings, "box.mcap")) << settings;
}
