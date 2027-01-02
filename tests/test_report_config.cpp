// The settings a run used, by sensor: RUN-Config.md and the viewer's Config tab.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "../src/platform.hpp"
#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/slam_log.hpp"
#include "report_config.hpp"

using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

struct Folder {
  fs::path dir = fs::temp_directory_path() / ("lio_report_config_" + std::to_string(platform::processId()));
  Folder() {
    fs::remove_all(dir);
    fs::create_directories(dir);
  }
  ~Folder() { fs::remove_all(dir); }
};

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

std::string contentsOf(const fs::path& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

// LIO-SAM's example: the IMU turned over, x back, z down.
Config turnedOver() {
  Config c;
  c.pointCloudTopic = "/os_cloud_node/points";
  c.imuTopic = "/imu data: filtered";
  c.N_SCAN = 64, c.Horizon_SCAN = 1024, c.lidarMinRange = 0.5f, c.lidarMaxRange = 100;
  c.extrinsicRot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  c.extrinsicRPY << 0, 1, 0, -1, 0, 0, 0, 0, 1;
  c.extrinsicTrans << -0.006, 0.012, -0.029;
  c.selfBox << -2, 1, -1, 1, -1, 0.5;
  return c;
}

// The table row of `setting`, from its first | to the end of the line.
std::string rowOf(const std::string& text, const std::string& setting) {
  const auto at = text.find("| `" + setting + "` |");
  if (at == std::string::npos) return {};
  return text.substr(at, text.find('\n', at) - at);
}

Map mapWithLog(const Config& c) {
  Map map;
  map.slam = SlamLog{};
  map.slam->recording = "drive.mcap", map.slam->settings = settingsLine(c), map.slam->version = "0.4.0 (abc)";
  map.slam->made = "2027-01-02 12:00 UTC";
  return map;
}

}  // namespace

TEST(ReportConfig, ReadsBackEverySettingFromTheLine) {
  const Config c = turnedOver();
  const Config back = configFromSettingsLine(settingsLine(c));
  EXPECT_EQ(back.pointCloudTopic, c.pointCloudTopic);
  EXPECT_EQ(back.imuTopic, c.imuTopic);
  EXPECT_EQ(back.N_SCAN, 64);
  EXPECT_EQ(back.Horizon_SCAN, 1024);
  EXPECT_FLOAT_EQ(back.lidarMinRange, 0.5f);
  EXPECT_TRUE(back.extrinsicRot.isApprox(c.extrinsicRot));
  EXPECT_TRUE(back.extrinsicRPY.isApprox(c.extrinsicRPY));
  EXPECT_TRUE(back.extrinsicTrans.isApprox(c.extrinsicTrans));
  EXPECT_TRUE(back.selfBox.isApprox(c.selfBox));
  EXPECT_EQ(settingsLine(back), settingsLine(c));
}

TEST(ReportConfig, SaysWhenTheLineCannotBeRead) {
  EXPECT_THROW(configFromSettingsLine(""), std::runtime_error);
  EXPECT_THROW(configFromSettingsLine("N_SCAN: [1, 2"), std::runtime_error);
}

TEST(ReportConfig, HasATablePerSensorAndStage) {
  const std::string text = runConfigText(turnedOver());
  for (const char* heading : {"## Lidar", "## IMU", "## GPS", "## Features and mapping", "## Loop closure", "## Output"})
    EXPECT_TRUE(has(text, heading)) << heading << "\n" << text;
  EXPECT_TRUE(has(rowOf(text, "pointCloudTopic"), "/os_cloud_node/points")) << text;
  EXPECT_TRUE(has(rowOf(text, "lidarMaxRange"), "| 100 | m |")) << rowOf(text, "lidarMaxRange");
  EXPECT_TRUE(has(rowOf(text, "imuTopic"), "/imu data: filtered")) << rowOf(text, "imuTopic");
}

TEST(ReportConfig, MarksOnlyWhatDiffersFromTheDefault) {
  const std::string text = runConfigText(turnedOver());
  EXPECT_TRUE(has(rowOf(text, "lidarMinRange"), "changed")) << rowOf(text, "lidarMinRange");
  EXPECT_FALSE(has(rowOf(text, "imuAccNoise"), "changed")) << rowOf(text, "imuAccNoise");
  EXPECT_TRUE(has(rowOf(text, "extrinsicRot"), "changed")) << rowOf(text, "extrinsicRot");
  // The same after the round trip through the line, where 9e-4 comes back as 0.000899999985.
  const std::string back = runConfigText(configFromSettingsLine(settingsLine(turnedOver())));
  EXPECT_FALSE(has(rowOf(back, "imuAccNoise"), "changed")) << rowOf(back, "imuAccNoise");
  EXPECT_TRUE(has(rowOf(back, "imuAccNoise"), "| 0.0009 |")) << rowOf(back, "imuAccNoise");
}

TEST(ReportConfig, GivesTheRotationsAsAnglesToo) {
  const std::string text = runConfigText(turnedOver());
  // x back and z down: turned 180° about y.
  EXPECT_TRUE(has(rowOf(text, "extrinsicRot"), "roll 180°, pitch 0°, yaw 180°")) << rowOf(text, "extrinsicRot");
  EXPECT_TRUE(has(rowOf(text, "extrinsicRot"), "[-1 0 0; 0 1 0; 0 0 -1]")) << rowOf(text, "extrinsicRot");
  EXPECT_TRUE(has(rowOf(text, "extrinsicRPY"), "yaw -90°")) << rowOf(text, "extrinsicRPY");
}

TEST(ReportConfig, SaysPlainlyWhenGpsIsNotUsed) {
  Config c = turnedOver();
  std::string text = runConfigText(c);
  const auto gps = text.substr(text.find("## GPS"));
  EXPECT_TRUE(has(gps.substr(0, gps.find("\n## ", 3)), "Not used")) << text;
  EXPECT_TRUE(rowOf(text, "gpsCovThreshold").empty()) << text;
  c.gpsFactors = true, c.gpsFixTopic = "/gnss1/fix";
  text = runConfigText(c);
  EXPECT_TRUE(has(rowOf(text, "gpsFixTopic"), "/gnss1/fix")) << text;
  EXPECT_FALSE(rowOf(text, "gpsCovThreshold").empty()) << text;
}

TEST(ReportConfig, NamesTheRunWhenItIsKnown) {
  const Map map = mapWithLog(turnedOver());
  const std::string text = runConfigOfMap(map);
  EXPECT_TRUE(has(text, "drive.mcap")) << text;
  EXPECT_TRUE(has(text, "2027-01-02 12:00 UTC")) << text;
  EXPECT_TRUE(has(text, "0.4.0 (abc)")) << text;
  EXPECT_TRUE(has(rowOf(text, "lidarMaxRange"), "| 100 |")) << text;
  EXPECT_TRUE(runConfigOfMap(Map{}).empty());
}

TEST(ReportConfig, WritesTheFileOnlyForAMapWithItsSettings) {
  Folder f;
  writeRunConfig(Map{}, (f.dir / "old").string());
  EXPECT_FALSE(fs::exists(f.dir / "old" / "RUN-Config.md"));

  writeRunConfig(mapWithLog(turnedOver()), (f.dir / "map").string());
  const std::string text = contentsOf(f.dir / "map" / "RUN-Config.md");
  EXPECT_TRUE(has(text, "## Lidar")) << text;
  EXPECT_FALSE(fs::exists(f.dir / "map" / "RUN-Config.md.part"));
}

TEST(ReportConfig, LeavesNoPartFileWhenWritingFails) {
  Folder f;
  fs::create_directories(f.dir / "map" / "RUN-Config.md");  // a folder where the file should go
  EXPECT_THROW(writeRunConfig(mapWithLog(turnedOver()), (f.dir / "map").string()), std::exception);
  EXPECT_FALSE(fs::exists(f.dir / "map" / "RUN-Config.md.part"));
}

TEST(ReportConfig, ReadsTheSettingsOfASavedSlamLog) {
  Folder f;
  const Map made = mapWithLog(turnedOver());
  writeSlamLog(*made.slam, (f.dir / "slam-log.csv").string());
  Map opened;
  opened.slam = readSlamLog((f.dir / "slam-log.csv").string());
  // The log keeps no commas or quotes in its header: they come back as ;
  EXPECT_NE(opened.slam->settings, made.slam->settings);
  EXPECT_EQ(runConfigOfMap(opened), runConfigOfMap(made));
}

// As a run of the Ouster drive on 2027-01-02 saved it, at 100 m reach.
TEST(ReportConfig, ReadsTheSettingsOfARealRun) {
  const Config c = configFromSettingsLine(
      "pointCloudTopic: /points_raw; imuTopic: /imu_correct; sensor: ouster; units: system; N_SCAN: 64; Horizon_SCAN:"
      " 1024; downsampleRate: 1; lidarMinRange: 0.5; lidarMaxRange: 100; imuAccNoise: 0.100000001; imuGyrNoise: 0.009"
      "99999978; imuAccBiasN: 0.00100000005; imuGyrBiasN: 9.99999975e-05; imuGravity: 9.80510998; imuRPYWeight: 0; ex"
      "trinsicRot: [-1; 0; 0; 0; -1; 0; 0; 0; 1]; extrinsicRPY: [1; 0; 0; 0; 1; 0; 0; 0; 1]; extrinsicTrans: [-0.0060"
      "000000000000001; 0.012; -0.029000000000000001]; useImuHeadingInitialization: false; imuHasOrientation: false; "
      "imuAccelerationInG: false; edgeThreshold: 1; surfThreshold: 0.100000001; edgeFeatureMinValidNum: 10; surfFeatu"
      "reMinValidNum: 100; odometrySurfLeafSize: 0.100000001; mappingCornerLeafSize: 0.0500000007; mappingSurfLeafSiz"
      "e: 0.100000001; z_tollerance: 1000; rotation_tollerance: 1000; numberOfCores: 4; mappingProcessInterval: 0; su"
      "rroundingkeyframeAddingDistThreshold: 1; surroundingkeyframeAddingAngleThreshold: 0.200000003; surroundingKeyf"
      "rameDensity: 2; surroundingKeyframeSearchRadius: 50; misclosureDistribute: false; misclosure: [0; 0; 0]; loopC"
      "losureEnableFlag: true; loopClosureForce: false; loopClosureFrequency: 1; surroundingKeyframeSize: 50; history"
      "KeyframeSearchRadius: 15; historyKeyframeSearchTimeDiff: 30; historyKeyframeSearchNum: 25; historyKeyframeFitn"
      "essScore: 0.300000012; gpsFactors: false; gpsFixTopic: ;;; useGpsElevation: false; gpsCovThreshold: 2; gpsSamp"
      "leDistance: 5; gpsAntenna: [0; 0; 0]; selfBox: [0; 0; 0; 0; 0; 0]");
  EXPECT_EQ(c.pointCloudTopic, "/points_raw");
  EXPECT_EQ(c.imuTopic, "/imu_correct");
  EXPECT_FLOAT_EQ(c.lidarMaxRange, 100);
  EXPECT_FLOAT_EQ(c.lidarMinRange, 0.5f);
  EXPECT_TRUE(c.extrinsicRot.isApprox(Eigen::Vector3d(-1, -1, 1).asDiagonal().toDenseMatrix()));
  EXPECT_NEAR(c.extrinsicTrans.x(), -0.006, 1e-9);
  EXPECT_FALSE(c.imuHasOrientation);
}
