// A map's unit comes from its source.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "coordinates.hpp"
#include "georeference.hpp"
#include "las_read.hpp"
#include "map_unit.hpp"

using namespace lio_sam_offline;

namespace {

std::string controlFile() {
  const auto path = (std::filesystem::temp_directory_path() / "lio_units_control.csv").string();
  std::ofstream(path) << "S1,775000,2960000,10\n";
  return path;
}

Map surveyed(Units units) {
  Map map;
  map.units = units;
  map.landmarks.resize(1);
  map.landmarks[0].surveyed = Eigen::Vector3d(1, 2, 3);
  return map;
}

}  // namespace

TEST(Units, ASystemGivesItsUnit) {
  EXPECT_EQ(unitsOfSystem(2249), Units::UsSurveyFeet);
  EXPECT_EQ(unitsOfSystem(32619), Units::Meters);
  EXPECT_EQ(unitsOfSystem(0), Units::Meters);
}

TEST(Units, ControlStatesTheUnit) {
  Map feet;
  importControl(feet, controlFile(), 0, Units::UsSurveyFeet);
  EXPECT_EQ(feet.units, Units::UsSurveyFeet);
  Map ofTheSystem;
  importControl(ofTheSystem, controlFile(), 2249);
  EXPECT_EQ(ofTheSystem.units, Units::UsSurveyFeet);
}

TEST(Units, SaysWhereTheUnitComesFrom) {
  Map map;
  EXPECT_EQ(unitSourceOf(map), UnitSource::Recording);
  EXPECT_EQ(describeUnit(map), "meters, as the recording is");
  EXPECT_EQ(describeUnit(surveyed(Units::UsSurveyFeet)), "US survey feet, from the control points");
  map.epsg = 2249, map.units = Units::UsSurveyFeet;
  EXPECT_EQ(describeUnit(map), "US survey feet, from the coordinate system EPSG:2249");
  map.epsg = 0;
  EXPECT_EQ(describeUnit(map), "US survey feet, as saved with the map");
  map.las = std::make_shared<const LasInfo>();
  EXPECT_EQ(describeUnit(map), "US survey feet, from the LAS file");
}

TEST(Units, RefusesAnotherUnit) {
  const Map meters;
  EXPECT_NO_THROW(requireUnit(meters, Units::System));
  EXPECT_NO_THROW(requireUnit(meters, Units::Meters));
  try {
    requireUnit(meters, Units::UsSurveyFeet);
    FAIL();
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("meters"), std::string::npos) << e.what();
  }
}

TEST(Units, ASystemGivenLaterKeepsTheControlUnit) {
  EXPECT_EQ(unitsAfterSystem(surveyed(Units::UsSurveyFeet), 32619), Units::UsSurveyFeet);
  EXPECT_EQ(unitsAfterSystem(Map{}, 2249), Units::UsSurveyFeet);
  EXPECT_EQ(unitsAfterSystem(Map{}, 32619), Units::Meters);
}

TEST(Units, WritesALength) {
  EXPECT_EQ(lengthText(0.5, unitOf(Units::UsSurveyFeet, 0), 3), "1.640 US ft");
  EXPECT_EQ(lengthText(0.5, unitOf(Units::Meters, 0), 2), "0.50 m");
}

namespace {

// The program's exit status; its output goes to `said`.
int run(const std::string& arguments, std::string& said) {
  const auto out = (std::filesystem::temp_directory_path() / "lio_units_said").string();
  const int status = std::system((std::string("\"") + LIO_SAM_PROGRAM + "\" " + arguments + " > \"" + out + "\" 2>&1").c_str());
  std::stringstream text;
  text << std::ifstream(out).rdbuf();
  said = text.str();
  return status;
}

}  // namespace

TEST(UnitsCommandLine, StatesInputUnitsAndNeverConvertsAMap) {
  const auto dir = std::filesystem::temp_directory_path() / "lio_units_cli";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const auto at = [&](const char* name) { return "\"" + (dir / name).string() + "\""; };
  Map map;
  map.cloud.reset(new MapCloud);
  map.cloud->push_back({});
  map.trajectory.resize(2);
  map.trajectory[1].position = {30, 0, 0}, map.trajectory[1].time = 1;
  map.sizes = {{1, 0}, {0, 0}};
  map.landmarks = {{"F1", {{0, {0, 0, 0}}}, {}}, {"F2", {{1, {0, 0, 0}}}, {}}};
  saveMap(map, (dir / "map").string());
  std::ofstream(dir / "feet.csv") << "F1,100,200,30\nF2,198.425,200,30\n";
  std::string said;

  EXPECT_NE(run("process nothing.mcap --sensor ouster/os64 --out " + at("p") + " --units us-survey-feet", said), 0);
  EXPECT_NE(said.find("a rosbag map is in meters"), std::string::npos) << said;
  EXPECT_NE(run("export " + at("map") + " --out " + at("a.ply") + " --units us-survey-feet", said), 0);
  EXPECT_NE(said.find("is not converted"), std::string::npos) << said;
  EXPECT_EQ(run("export " + at("map") + " --out " + at("b.ply") + " --units meters", said), 0) << said;
  ASSERT_EQ(run("adjust " + at("map") + " --control " + at("feet.csv") + " --units us-survey-feet --out " + at("f"), said), 0)
      << said;
  EXPECT_EQ(openMap((dir / "f").string()).units, Units::UsSurveyFeet);
  std::filesystem::remove_all(dir);
}
