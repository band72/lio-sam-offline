#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <mcap/writer.hpp>

#include "cdr_writer.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/mapper.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

class BagReader : public testing::Test {
 protected:
  fs::path dir = fs::temp_directory_path() / ("lio_bag_" + std::to_string(getpid()));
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
