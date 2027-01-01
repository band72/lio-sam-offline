// A map's unit comes from its source.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

#include "coordinates.hpp"
#include "georeference.hpp"
#include "las_read.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/audit.hpp"
#include "lio_sam_offline/rebuild.hpp"
#include "lio_sam_offline/report.hpp"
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

namespace {

// A length written in meters, or meters spoken of. Class names are in centimeters and do not match.
bool saysMeters(const std::string& text) { return std::regex_search(text, std::regex("[0-9] m\\b|\\bmeters\\b")); }

}  // namespace

TEST(Units, FeetReportsSayNoMeters) {
  const LengthUnit feet = unitOf(Units::UsSurveyFeet, 0);
  Map map;
  map.units = Units::UsSurveyFeet;
  map.landmarks.resize(1);
  map.landmarks[0].name = "A", map.landmarks[0].surveyed = Eigen::Vector3d(1, 2, 3);

  Adjustment adjusted;
  adjusted.map = map, adjusted.largestMove = 1, adjusted.errors = {{"A", 0.5, 0.01}};
  WholeMove moved;
  moved.map = map;
  moved.points.resize(1);
  moved.points[0].name = "A", moved.points[0].before = Eigen::Vector3d(1, 1, 1);
  Corrected corrected;
  corrected.map = map, corrected.sigma = 0.05, corrected.largestMove = 1;
  Rebuilt rebuilt;
  rebuilt.map = map, rebuilt.map.rebuilt = RebuildRecord{};
  rebuilt.map.rebuilt->spacing = 0.1;
  for (const auto& text : {describe(adjusted), describe(moved), describe(corrected), describe(rebuilt)}) {
    EXPECT_FALSE(saysMeters(text)) << text;
    EXPECT_NE(text.find("US "), std::string::npos) << text;
  }

  Accuracy check;
  check.horizontals = check.heights = 30, check.horizontal = 0.03, check.height = 0.04;
  const std::string statements = asprsStatements(check, 0.01, 0.01, feet);
  EXPECT_FALSE(saysMeters(statements)) << statements;
  EXPECT_NE(statements.find(" cm "), std::string::npos) << "the class keeps the standard's name";
  EXPECT_NE(statements.find("US ft"), std::string::npos) << statements;

  AuditTrail trail;
  record(trail, {"edit", "Moved", "", "", {}, {}});
  const std::string page = auditReport(trail, "m", {}, true, feet);
  EXPECT_FALSE(saysMeters(page)) << page;
}
