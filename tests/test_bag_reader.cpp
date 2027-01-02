#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mcap/writer.hpp>

#include "bag_formats.hpp"
#include "../src/platform.hpp"
#include "cdr_writer.hpp"
#include "../plugins/sensors/sensors.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/mapper.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

class BagReader : public testing::Test {
 protected:
  fs::path dir = fs::temp_directory_path() / ("lio_bag_" + std::to_string(lio_sam_offline::platform::processId()));
  void SetUp() override {
    fs::create_directories(dir);
    mcap::McapWriter w;
    ASSERT_TRUE(w.open((dir / "a.mcap").string(), mcap::McapWriterOptions("ros2")).ok());
    mcap::Schema imu("sensor_msgs/msg/Imu", "ros2msg", ""), cloud("sensor_msgs/msg/PointCloud2", "ros2msg", "");
    w.addSchema(imu);
    w.addSchema(cloud);
    mcap::Channel ci("/imu", "cdr", imu.id), cc("/points", "cdr", cloud.id);
    w.addChannel(ci);
    w.addChannel(cc);
    auto put = [&](const mcap::Channel& c, std::uint64_t t, const std::vector<std::byte>& d) {
      mcap::Message m;
      m.channelId = c.id;
      m.logTime = m.publishTime = t;
      m.data = d.data();
      m.dataSize = d.size();
      ASSERT_TRUE(w.write(m).ok());
    };
    put(ci, 3, imuMessage(3, 0));  // written out of order on purpose
    put(ci, 1, imuMessage(1, 0));
    put(cc, 2, velodyneCloud(2));
    w.close();
  }
  void TearDown() override { fs::remove_all(dir); }
  std::vector<std::int64_t> seconds(const std::string& path) {
    std::vector<std::int64_t> t;
    readBag(path, {"/points",
                   "/imu",
                   "",
                   [&](const LidarScan& s) { t.push_back(s.stampNs / 1000000000); },
                   [&](const ImuSample& s) { t.push_back(s.stampNs / 1000000000); },
                   {}});
    return t;
  }
};

TEST_F(BagReader, DeliversLidarAndImuInTimeOrder) {
  EXPECT_EQ(seconds((dir / "a.mcap").string()), (std::vector<std::int64_t>{1, 2, 3}));
}
TEST_F(BagReader, AcceptsBagFolder) { EXPECT_EQ(seconds(dir.string()).size(), 3u); }
TEST_F(BagReader, MissingTopicFailsAndNamesIt) {
  try {
    readBag(dir.string(), {"/nope", "", "", [](const LidarScan&) {}, {}, {}});
    FAIL() << "no error";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("/nope"), std::string::npos);
  }
}
TEST_F(BagReader, MissingFileFails) { EXPECT_THROW(readBag("/nonexistent.mcap", {}), std::runtime_error); }
TEST_F(BagReader, SummarizesBag) {
  Config c;
  c.pointCloudTopic = "/points";
  c.imuTopic = "/imu";
  auto s = summarizeBag(dir.string(), c);
  EXPECT_EQ(s.scans, 1u);
  EXPECT_EQ(s.points, 1u);
  EXPECT_EQ(s.imuSamples, 2u);
  EXPECT_EQ(s.maxRing, 5);
  EXPECT_TRUE(s.fixes.empty());
}
TEST_F(BagReader, CountsMessagesWithoutReadingThem) {
  EXPECT_EQ(countMessages(dir.string(), "/imu"), 2u);
  EXPECT_EQ(countMessages(dir.string(), "/nope"), 0u);
}
TEST_F(BagReader, MappingReportsProgress) {
  Config c;
  c.pointCloudTopic = "/points";
  c.imuTopic = "/imu";
  Mapper mapper(c);
  std::vector<std::size_t> read;
  mapBag(dir.string(), c, mapper, [&](const RunProgress& p) {
    EXPECT_EQ(p.scansTotal, 1u);
    read.push_back(p.scansRead);
    return true;
  });
  EXPECT_EQ(read, std::vector<std::size_t>{1});
  EXPECT_EQ(mapper.mapped() + mapper.skipped(), 1u);
}
TEST_F(BagReader, MappingStopsWhenAsked) {
  Config c;
  c.pointCloudTopic = "/points";
  c.imuTopic = "/imu";
  Mapper mapper(c);
  mapBag(dir.string(), c, mapper, [](const RunProgress&) { return false; });
  EXPECT_EQ(mapper.mapped(), 0u);  // stopped before the IMU data that the scan needs
  EXPECT_EQ(mapper.skipped(), 1u);
}

namespace {

// Seconds `from` to `to`: an IMU sample each, and a scan half a second later. The first two are swapped in the file.
std::vector<RawMessage> stretch(int from, int to, bool ros1) {
  std::vector<RawMessage> out;
  for (int t = from; t <= to; ++t) {
    out.push_back({"/imu", "sensor_msgs/msg/Imu", t * 1000000000LL, imuMessage(t, 0, ros1)});
    out.push_back({"/points", "sensor_msgs/msg/PointCloud2", t * 1000000000LL + 500000000, velodyneCloud(t, ros1)});
  }
  std::swap(out[0], out[1]);
  return out;
}

}  // namespace

class Formats : public BagReader {
 protected:
  void SetUp() override { fs::create_directories(dir); }
  std::string at(const std::string& name) const { return (dir / name).string(); }
  // IMU and scan of each second in turn.
  void expect(const std::string& path, int from, int to, std::size_t files = 1) {
    std::vector<std::int64_t> want;
    for (int t = from; t <= to; ++t) want.insert(want.end(), 2, t);
    EXPECT_EQ(seconds(path), want) << path;
    EXPECT_EQ(recordingFiles(path).size(), files) << path;
    EXPECT_EQ(countMessages(path, "/points"), std::size_t(to - from + 1)) << path;
  }
  std::string errorOf(const std::string& path) {
    try {
      seconds(path);
    } catch (const std::runtime_error& e) {
      return e.what();
    }
    return "no error";
  }
};

TEST_F(Formats, SaysPlainlyWhenThereIsNoImuAtAll) {
  auto only = stretch(1, 2, true);
  only.erase(std::remove_if(only.begin(), only.end(), [](const RawMessage& m) { return m.topic == "/imu"; }), only.end());
  writeRos1(at("a.bag"), only);
  const std::string said = errorOf(at("a.bag"));
  EXPECT_NE(said.find("no IMU topic '/imu'"), std::string::npos) << said;
  EXPECT_NE(said.find("it has no IMU at all, and a map needs one"), std::string::npos) << said;
}

TEST_F(Formats, Ros1Values) {
  writeRos1(at("a.bag"), stretch(1, 1, true));
  readBag(at("a.bag"), {"/points",
                        "/imu",
                        "",
                        [](const LidarScan& s) {
                          EXPECT_EQ(s.stampNs, 1000000000);
                          ASSERT_EQ(s.points.size(), 1u);
                          EXPECT_EQ(s.points[0].y, 2);
                          EXPECT_EQ(s.points[0].ring, 5);
                          EXPECT_FLOAT_EQ(s.points[0].time, 0.05f);
                        },
                        [](const ImuSample& s) {
                          EXPECT_EQ(s.orientation.w(), 0.8);
                          EXPECT_EQ(s.angularVelocity.y(), 2);
                          EXPECT_EQ(s.linearAcceleration.z(), 9.8);
                        },
                        {}});
}
TEST_F(Formats, Ros1InEveryCompression) {
  for (const char* c : {"none", "bz2", "lz4"}) {
    writeRos1(at("a.bag"), stretch(1, 9, true), c);
    expect(at("a.bag"), 1, 9);
  }
  writeRos1(at("a.bag"), stretch(1, 9, true), "zip");
  EXPECT_NE(errorOf(at("a.bag")).find("damaged"), std::string::npos);
}
TEST_F(Formats, Ros1CutOffWhileRecording) {
  writeRos1(at("a.bag.active"), stretch(1, 9, true), "lz4", false);
  expect(at("a.bag.active"), 1, 9);
}
TEST_F(Formats, Ros1DamageIsAnError) {
  writeRos1(at("a.bag"), stretch(1, 9, true));
  const auto size = fs::file_size(at("a.bag"));
  std::ifstream in(at("a.bag"), std::ios::binary);
  const std::string good{std::istreambuf_iterator<char>(in), {}};
  // Cut or spoiled anywhere: never a crash, and never fewer messages without a word.
  for (std::size_t n = 13; n < size; n += 97) {
    std::ofstream(at("b.bag"), std::ios::binary) << good.substr(0, n);
    EXPECT_NE(errorOf(at("b.bag")), "no error") << n;
    std::string spoiled = good;
    for (std::size_t i = n; i < std::min<std::size_t>(size, n + 4); ++i) spoiled[i] = '\xff';
    std::ofstream(at("b.bag"), std::ios::binary) << spoiled;
    errorOf(at("b.bag"));
  }
  std::ofstream(at("old.bag")) << "#ROSBAG V1.1\n and more";
  EXPECT_NE(errorOf(at("old.bag")).find("migrate"), std::string::npos);
}
TEST_F(Formats, McapCutOffWhileRecording) {
  {
    mcap::McapWriterOptions options("ros2");
    options.chunkSize = 2000;  // a few seconds
    mcap::McapWriter w;
    ASSERT_TRUE(w.open(at("a.mcap"), options).ok());
    std::map<std::string, mcap::ChannelId> ids;
    for (const auto& r : stretch(1, 40, false)) {
      if (!ids.count(r.topic)) {
        mcap::Schema type(r.type, "ros2msg", "");
        w.addSchema(type);
        mcap::Channel c(r.topic, "cdr", type.id);
        w.addChannel(c);
        ids[r.topic] = c.id;
      }
      mcap::Message m;
      m.channelId = ids[r.topic];
      m.logTime = m.publishTime = std::uint64_t(r.time);
      m.data = r.data.data();
      m.dataSize = r.data.size();
      ASSERT_TRUE(w.write(m).ok());
    }
    w.close();
  }
  expect(at("a.mcap"), 1, 40);
  std::ifstream in(at("a.mcap"), std::ios::binary);
  const std::string whole{std::istreambuf_iterator<char>(in), {}};
  std::size_t most = 0;
  for (std::size_t n = whole.size() / 4; n < whole.size(); n += 61) {
    std::ofstream(at("b.mcap"), std::ios::binary) << whole.substr(0, n);
    std::vector<std::int64_t> t;
    ASSERT_NO_THROW(t = seconds(at("b.mcap"))) << n;
    EXPECT_TRUE(std::is_sorted(t.begin(), t.end())) << n;
    EXPECT_GE(t.size(), most) << n;
    most = t.size();
  }
  EXPECT_EQ(most, 80u);
  // Damage is not taken for the end.
  std::string spoiled = whole.substr(0, whole.size() * 3 / 4);
  for (std::size_t i = 300; i < 304; ++i) spoiled[i] = char(~spoiled[i]);  // in the first chunk
  std::ofstream(at("b.mcap"), std::ios::binary) << spoiled;
  EXPECT_NE(errorOf(at("b.mcap")), "no error");
}
TEST_F(Formats, Ros1Livox) {
  CdrWriter w(true);
  w.header(5, 0, "livox").put<std::uint64_t>(0).put<std::uint32_t>(1).put<std::uint32_t>(0).put<std::uint32_t>(1);
  w.put<std::uint32_t>(1000000).put(1.f).put(2.f).put(3.f).put<std::uint8_t>(9).put<std::uint8_t>(0).put<std::uint8_t>(3);
  const auto scan = decodeLidar("livox_ros_driver/msg/CustomMsg", w.bytes.data(), w.bytes.size(), Encoding::Ros1);
  ASSERT_EQ(scan.points.size(), 1u);
  EXPECT_EQ(scan.stampNs, 5000000000);
  EXPECT_EQ(scan.points[0].z, 3);
  EXPECT_EQ(scan.points[0].ring, 3);
}
TEST_F(Formats, Db3PlainAndCompressed) {
  writeDb3(at("a.db3"), stretch(1, 9, false));
  expect(at("a.db3"), 1, 9);
  writeDb3(at("m.db3"), stretch(1, 9, false), true);
  expect(at("m.db3"), 1, 9);
  compressFile(at("a.db3"), at("f.db3.zstd"));
  expect(at("f.db3.zstd"), 1, 9);
  fs::resize_file(at("f.db3.zstd"), fs::file_size(at("f.db3.zstd")) / 2);
  EXPECT_NE(errorOf(at("f.db3.zstd")), "no error");
}
TEST_F(Formats, PartsNumberedAndInTouchAreOneRecording) {
  fs::create_directories(at("ros1"));
  writeRos1(at("ros1/walk_2024-05-01-10-20-30_0.bag"), stretch(1, 3, true));
  writeRos1(at("ros1/walk_2024-05-01-10-20-33_1.bag"), stretch(4, 6, true));
  writeRos1(at("ros1/walk_2024-05-01-10-20-36_2.bag"), stretch(7, 9, true));
  expect(at("ros1"), 1, 9, 3);
  expect(at("ros1/walk_2024-05-01-10-20-33_1.bag"), 1, 9, 3);                     // any part means all
  writeRos1(at("ros1/walk_2024-05-01-10-30-00_3.bag"), stretch(600, 602, true));  // another recording
  expect(at("ros1/walk_2024-05-01-10-20-33_1.bag"), 1, 9, 3);
  expect(at("ros1/walk_2024-05-01-10-30-00_3.bag"), 600, 602);
  EXPECT_NE(errorOf(at("ros1")).find("separate recordings"), std::string::npos);
}
TEST_F(Formats, PartsListedInMetadata) {
  for (int k = 0; k < 11; ++k) writeDb3(at("long_" + std::to_string(k) + ".db3"), stretch(10 * k, 10 * k + 5, false));  // paused
  writeDb3(at("old_copy.db3"), stretch(0, 2, false));
  std::ofstream meta(at("metadata.yaml"));
  meta << "rosbag2_bagfile_information:\n  relative_file_paths:\n";
  for (int k = 0; k < 11; ++k) meta << "    - long/long_" << k << ".db3\n";  // with the folder, as early versions wrote it
  meta.close();
  EXPECT_EQ(recordingFiles(dir.string()).size(), 11u);
  EXPECT_EQ(seconds(at("long_3.db3")).size(), 11u * 12);
  expect(at("old_copy.db3"), 0, 2);
  fs::remove(at("long_4.db3"));
  EXPECT_NE(errorOf(dir.string()).find("long_4.db3"), std::string::npos);
}
TEST_F(Formats, MessagesMixedWherePartsMeet) {
  auto a = stretch(1, 4, true), b = stretch(5, 8, true);
  std::swap(a.back(), b.front());  // written to the wrong side
  writeRos1(at("x_0.bag"), a);
  writeRos1(at("x_1.bag"), b);
  expect(at("x_0.bag"), 1, 8, 2);
}
TEST_F(Formats, SaysWhatIsWrong) {
  EXPECT_NE(errorOf(dir.string()).find("no .mcap, .db3 or .bag"), std::string::npos);
  std::ofstream(at("empty.db3")).close();
  EXPECT_NE(errorOf(at("empty.db3")).find("empty"), std::string::npos);
  std::ofstream(at("text.bag")) << "hello, this is not a recording";
  EXPECT_NE(errorOf(at("text.bag")).find("not a recording"), std::string::npos);
  auto raw = stretch(1, 3, true);
  for (auto& m : raw)
    if (m.topic == "/points") m.topic = "/packets", m.type = "velodyne_msgs/msg/VelodyneScan";
  writeRos1(at("raw.bag"), raw);
  EXPECT_NE(errorOf(at("raw.bag")).find("raw packets"), std::string::npos);
}
TEST_F(Formats, FindsTopicsInAnyFormat) {
  writeRos1(at("a.bag"), stretch(1, 2, true));
  Config c;
  findTopics(at("a.bag"), c);
  EXPECT_EQ(c.pointCloudTopic, "/points");
  EXPECT_EQ(c.imuTopic, "/imu");
}

// An index that points just past its chunk made the MCAP library read what is not there.
TEST_F(BagReader, RefusesAnIndexThatPointsPastItsChunk) {
  std::string bytes;
  {
    std::ifstream in(dir / "a.mcap", std::ios::binary);
    bytes.assign(std::istreambuf_iterator<char>(in), {});
  }
  const auto number = [&](std::size_t at, int size) {
    std::uint64_t v = 0;
    std::memcpy(&v, bytes.data() + at, std::size_t(size));
    return v;
  };
  std::uint64_t chunk = 0;
  int changed = 0;
  for (std::size_t at = 8; at + 9 <= bytes.size() - 8; at += 9 + number(at + 1, 8)) {
    if (bytes[at] == 6) chunk = number(at + 9 + 16, 8);  // its size, unpacked
    if (bytes[at] != 7) continue;                        // a message index
    for (std::size_t i = 0; i < number(at + 11, 4); i += 16, ++changed) std::memcpy(&bytes[at + 15 + i + 8], &chunk, 8);
  }
  ASSERT_GT(changed, 0);
  std::ofstream(dir / "bad.mcap", std::ios::binary) << bytes;
  EXPECT_THROW(seconds((dir / "bad.mcap").string()), std::runtime_error);
}
