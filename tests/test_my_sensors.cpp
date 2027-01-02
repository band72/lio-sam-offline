// My sensors: settings saved as a sensor model of one's own, and the settings last used.
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "my_sensors.hpp"
#include "sensors.hpp"
#include "shell.hpp"

using namespace lio_sam_offline;
using namespace test_shell;

namespace {

// For the whole test program and the programs it runs: the tests never write to the real folders.
const bool kAside = [] {
  setIfUnset("LIO_SAM_SENSORS", (std::filesystem::temp_directory_path() / "lio_sam_test_sensors").string());
  setIfUnset("LIO_SAM_LAST_SETTINGS", (std::filesystem::temp_directory_path() / "lio_sam_test_last.yaml").string());
  return true;
}();

std::string freshFolder(const char* name) {
  const auto path = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(path);
  return path.string();
}

// LIO-SAM's example mounting on an Ouster: something that differs from every model.
Config rig() {
  Config c = presetConfig("ouster/os64");
  c.extrinsicRot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  c.extrinsicRPY << 0, 1, 0, -1, 0, 0, 0, 0, 1;
  c.imuTopic = "/imu/data";
  return c;
}

std::string contents(const std::string& path) {
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  return text.str();
}

}  // namespace

TEST(MySensors, SavesAndLoadsOneOfMyOwn) {
  const std::string folder = freshFolder("lio_my_sensors_a");
  EXPECT_TRUE(mySensorPresets(folder).empty());  // no folder yet: none
  EXPECT_EQ(saveMySensor(rig(), "OS1-64 + 3DM-GX5-25", folder), "mine/os1-64-3dm-gx5-25");
  const auto mine = mySensorPresets(folder);
  ASSERT_EQ(mine.size(), 1u);
  EXPECT_EQ(mine[0].name, "mine/os1-64-3dm-gx5-25");
  EXPECT_EQ(mine[0].label, "OS1-64 + 3DM-GX5-25");
  const Config back = parseConfig(mine[0].yaml, mine[0].name);
  EXPECT_EQ(back.extrinsicRPY, rig().extrinsicRPY);
  EXPECT_EQ(back.extrinsicRot, rig().extrinsicRot);
  EXPECT_EQ(back.imuTopic, "/imu/data");
  EXPECT_EQ(back.sensor, SensorType::Ouster);
}

TEST(MySensors, AreAmongTheModelsEverywhere) {
  const std::string folder = freshFolder("lio_my_sensors_b");
  Restore keep("LIO_SAM_SENSORS");
  setVariable("LIO_SAM_SENSORS", folder);
  saveMySensor(rig(), "My rig", folder);
  const auto all = presetsWithMine();
  ASSERT_EQ(all.size(), sensorPresets().size() + 1);
  EXPECT_EQ(all.back().name, "mine/my-rig");
  EXPECT_EQ(presetConfig("mine/my-rig").extrinsicRPY, rig().extrinsicRPY);  // by name, as --sensor does
  EXPECT_THROW(presetConfig("mine/nobody"), std::runtime_error);
}

TEST(MySensors, NamesAreFileNames) {
  EXPECT_EQ(sensorSlug("  Ouster/OS1 (64)!  "), "ouster-os1-64");
  EXPECT_EQ(sensorSlug("OS1-64 + 3DM-GX5-25"), "os1-64-3dm-gx5-25");
  EXPECT_THROW(sensorSlug(" +!/ "), std::runtime_error);
  const std::string folder = freshFolder("lio_my_sensors_c");
  EXPECT_FALSE(mySensorTaken("My rig", folder));
  saveMySensor(rig(), "My rig", folder);
  EXPECT_TRUE(mySensorTaken("my RIG", folder));  // the same file
  Config other = rig();
  other.imuTopic = "/other";
  saveMySensor(other, "My rig", folder);  // replaced
  ASSERT_EQ(mySensorPresets(folder).size(), 1u);
  EXPECT_EQ(parseConfig(mySensorPresets(folder)[0].yaml, "x").imuTopic, "/other");
}

TEST(MySensors, RemembersTheSettingsLastUsed) {
  const std::string path = (std::filesystem::path(freshFolder("lio_my_sensors_d")) / "state" / "last.yaml").string();
  EXPECT_FALSE(lastSettings(path));
  rememberSettings(rig(), path);
  const auto back = lastSettings(path);
  ASSERT_TRUE(back);
  EXPECT_EQ(back->extrinsicRPY, rig().extrinsicRPY);
  EXPECT_EQ(back->imuTopic, "/imu/data");
  std::ofstream(path) << "not: [settings";
  EXPECT_FALSE(lastSettings(path));                                       // damaged: as if none
  EXPECT_NO_THROW(rememberSettings(rig(), path + "/below/a/file.yaml"));  // never a second error
}

TEST(MySensors, AreWhereTheyAreToldOrInTheUsualFolders) {
  Restore a("LIO_SAM_SENSORS"), b("LIO_SAM_LAST_SETTINGS"), c("XDG_DATA_HOME"), d("XDG_STATE_HOME"), e("HOME");
  setVariable("LIO_SAM_SENSORS", "/somewhere/sensors");
  setVariable("LIO_SAM_LAST_SETTINGS", "/somewhere/last.yaml");
  EXPECT_EQ(mySensorsFolder(), "/somewhere/sensors");
  EXPECT_EQ(lastSettingsPath(), "/somewhere/last.yaml");
  unsetVariable("LIO_SAM_SENSORS"), unsetVariable("LIO_SAM_LAST_SETTINGS");
#ifdef _WIN32
  const Restore local("LOCALAPPDATA");
  setVariable("LOCALAPPDATA", "C:\\Users\\someone\\AppData\\Local");
  EXPECT_EQ(mySensorsFolder(), "C:\\Users\\someone\\AppData\\Local\\lio-sam-offline\\sensors");
  EXPECT_EQ(lastSettingsPath(), "C:\\Users\\someone\\AppData\\Local\\lio-sam-offline\\last-settings.yaml");
#else
  setVariable("XDG_DATA_HOME", "/data"), setVariable("XDG_STATE_HOME", "/state");
  EXPECT_EQ(mySensorsFolder(), "/data/lio-sam-offline/sensors");
  EXPECT_EQ(lastSettingsPath(), "/state/lio-sam-offline/last-settings.yaml");
  unsetVariable("XDG_DATA_HOME"), unsetVariable("XDG_STATE_HOME"), setVariable("HOME", "/home/someone");
  EXPECT_EQ(mySensorsFolder(), "/home/someone/.local/share/lio-sam-offline/sensors");
  EXPECT_EQ(lastSettingsPath(), "/home/someone/.local/state/lio-sam-offline/last-settings.yaml");
#endif
}

TEST(MySensorsCommandLine, ListsAndUsesMine) {
  const std::string folder = freshFolder("lio_my_sensors_cli");
  saveMySensor(rig(), "My rig", folder);
  const auto tmp = std::filesystem::temp_directory_path();
  const std::string said = (tmp / "lio_my_sensors_said.txt").string(), out = (tmp / "lio_my_sensors_out.yaml").string();
  const Restore keep("LIO_SAM_SENSORS");
  setVariable("LIO_SAM_SENSORS", folder);
  const std::string program = "\"" LIO_SAM_PROGRAM "\" ";
  ASSERT_EQ(run(program + "sensors > \"" + said + "\""), 0);
  EXPECT_NE(contents(said).find("mine/my-rig"), std::string::npos) << contents(said);
  EXPECT_NE(contents(said).find("My rig"), std::string::npos);
  ASSERT_EQ(run(program + "settings mine/my-rig --out \"" + out + "\" > \"" + said + "\""), 0);
  EXPECT_EQ(loadConfig(out).extrinsicRPY, rig().extrinsicRPY);
}
