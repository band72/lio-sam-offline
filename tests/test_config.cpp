#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "lio_sam_offline/config.hpp"
#include "../src/platform.hpp"
using namespace lio_sam_offline;

static Config load(const std::string& body) {
  auto p =
      std::filesystem::temp_directory_path() / ("lio_cfg_" + std::to_string(lio_sam_offline::platform::processId()) + ".yaml");
  std::ofstream(p) << "/**:\n  ros__parameters:\n" << body;
  struct Cleanup {
    std::filesystem::path p;
    ~Cleanup() { std::filesystem::remove(p); }
  } c{p};
  return loadConfig(p.string());
}

TEST(Config, HonorsVelodyneSensor) { EXPECT_EQ(load("    sensor: velodyne\n").sensor, SensorType::Velodyne); }
TEST(Config, HonorsOusterSensor) { EXPECT_EQ(load("    sensor: ouster\n").sensor, SensorType::Ouster); }
TEST(Config, RejectsUnknownSensor) { EXPECT_THROW(load("    sensor: sonar\n"), std::runtime_error); }
TEST(Config, RequiresSensor) { EXPECT_THROW(load("    N_SCAN: 16\n"), std::runtime_error); }

TEST(Config, ReadsValuesAndKeepsDefaultsForTheRest) {
  auto c = load(
      "    sensor: velodyne\n    N_SCAN: 16\n    lidarMinRange: 1.0\n    loopClosureEnableFlag: false\n    imuTopic: \"/imu_correct\"\n");
  EXPECT_EQ(c.N_SCAN, 16);
  EXPECT_FLOAT_EQ(c.lidarMinRange, 1.0f);
  EXPECT_FALSE(c.loopClosureEnableFlag);
  EXPECT_EQ(c.imuTopic, "/imu_correct");
  EXPECT_FLOAT_EQ(c.mappingSurfLeafSize, 0.4f);
}

TEST(Config, ReadsExtrinsicRotationRowByRow) {
  auto c = load("    sensor: ouster\n    extrinsicRot: [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]\n");
  EXPECT_DOUBLE_EQ(c.extrinsicRot(0, 1), -1.0);
  EXPECT_DOUBLE_EQ(c.extrinsicRot(1, 0), 1.0);
}

TEST(Config, RejectsExtrinsicOfWrongLength) {
  EXPECT_THROW(load("    sensor: ouster\n    extrinsicTrans: [1.0, 2.0]\n"), std::runtime_error);
}

TEST(Config, ErrorNamesTheBadKey) {
  try {
    load("    sensor: ouster\n    N_SCAN: many\n");
    FAIL() << "no error";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("N_SCAN"), std::string::npos);
  }
}

TEST(Config, ReportsUnknownKeysButNotUnusedUpstreamOnes) {
  auto c = load("    sensor: ouster\n    use_sim_time: true\n    mapFrame: map\n    lidarMinRnage: 2.0\n");
  EXPECT_EQ(c.unknownKeys, std::vector<std::string>{"lidarMinRnage"});
}

TEST(Config, MissingFileFails) { EXPECT_THROW(loadConfig("/nonexistent.yaml"), std::runtime_error); }

TEST(Config, SavedSettingsReadBackTheSame) {
  const auto path =
      (std::filesystem::temp_directory_path() / ("lio_saved_" + std::to_string(lio_sam_offline::platform::processId()) + ".yaml"))
          .string();
  Config c = load("    sensor: velodyne\n    imuAccNoise: 0.0001234567\n    mappingProcessInterval: 0.0\n    numberOfCores: 7\n");
  c.extrinsicRot << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  c.extrinsicTrans = {0.1, 0.2, 0.3};
  c.loopClosureEnableFlag = false;
  c.misclosureDistribute = true;
  c.misclosure = {0.1234, -0.5, 0.01};
  c.imuTopic = "/imu: odd # name";
  saveConfig(c, path);
  const Config r = loadConfig(path);
  saveConfig(r, path + "2");
  const auto text = [](const std::string& p) {
    std::ifstream in(p);
    return std::string(std::istreambuf_iterator<char>(in), {});
  };
  EXPECT_EQ(text(path), text(path + "2"));
  EXPECT_EQ(r.imuAccNoise, c.imuAccNoise);
  EXPECT_EQ(r.sensor, SensorType::Velodyne);
  EXPECT_EQ(r.extrinsicRot, c.extrinsicRot);
  EXPECT_EQ(r.extrinsicTrans, c.extrinsicTrans);
  EXPECT_FALSE(r.loopClosureEnableFlag);
  EXPECT_TRUE(r.misclosureDistribute);
  EXPECT_EQ(r.misclosure, c.misclosure);
  EXPECT_EQ(r.numberOfCores, 7);
  EXPECT_EQ(r.imuTopic, c.imuTopic);
  EXPECT_TRUE(r.unknownKeys.empty());
  std::filesystem::remove(path);
  std::filesystem::remove(path + "2");
}

TEST(Config, MisclosureNeedsAnAmountAndNoForcing) {
  Config c;
  c.misclosureDistribute = true;
  EXPECT_THROW(checkConfig(c), std::runtime_error);
  c.misclosure = {0.1, 0, 0};
  EXPECT_NO_THROW(checkConfig(c));
  c.loopClosureForce = true;
  EXPECT_THROW(checkConfig(c), std::runtime_error);
}
TEST(Config, NamesASettingThatCannotWork) {
  Config c;
  EXPECT_NO_THROW(checkConfig(c));
  c.lidarMaxRange = 1;
  try {
    checkConfig(c);
    FAIL() << "no error";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("lidarMaxRange"), std::string::npos);
  }
  c = {};
  c.mappingSurfLeafSize = 0;
  EXPECT_THROW(checkConfig(c), std::runtime_error);
}

TEST(Config, ReadsTheUnitsOfMapsSavedWithTheBritishSpelling) {
  EXPECT_EQ(unitsFrom("metres"), Units::Meters);  // old spelling
  EXPECT_EQ(unitsFrom("meters"), Units::Meters);
  EXPECT_STREQ(textOf(Units::Meters), "meters");
}
