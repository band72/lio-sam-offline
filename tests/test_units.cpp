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
#include "lio_sam_offline/map_optimization.hpp"
#include "lio_sam_offline/rebuild.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_unit.hpp"
#include "shell.hpp"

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

TEST(Units, AnotherSystemSaysItsOwnUnit) {
  Map map = surveyed(Units::Meters);
  map.epsg = 32619;
  EXPECT_EQ(unitsToRead(map, 2249), Units::System);
  EXPECT_EQ(unitsToRead(map, 32619), Units::Meters);
  EXPECT_EQ(unitsToRead(map, 0), Units::Meters);
  Map unnamed = surveyed(Units::System);
  EXPECT_EQ(unitsAfterSystem(unnamed, 2249), Units::Meters);  // its numbers were read as meters
}

TEST(Units, WritesALength) {
  EXPECT_EQ(lengthText(0.5, unitOf(Units::UsSurveyFeet, 0), 3), "1.640 US ft");
  EXPECT_EQ(lengthText(0.5, unitOf(Units::Meters, 0), 2), "0.50 m");
}

namespace {

// The program's exit status; its output goes to `said`.
int run(const std::string& arguments, std::string& said) {
  // One file for each test: ctest runs them at the same time.
  const auto out = (std::filesystem::temp_directory_path() /
                    (std::string("lio_units_said_") + ::testing::UnitTest::GetInstance()->current_test_info()->name()))
                       .string();
  const int status = test_shell::run(std::string("\"") + LIO_SAM_PROGRAM + "\" " + arguments + " > \"" + out + "\" 2>&1");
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

TEST(UnitsCommandLine, KeepsEachNumberInItsOwnUnit) {
  const auto dir = std::filesystem::temp_directory_path() / "lio_units_cli2";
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
  // Placed in a meter system, by control that was in meters.
  map.units = Units::Meters, map.epsg = 32619, map.origin = Eigen::Vector3d(500000, 4600000, 0);
  saveMap(map, (dir / "map").string());
  // 30 m apart, in feet.
  std::ofstream(dir / "feet.csv") << "F1,775000,2960000,30\nF2,775098.425,2960000,30\n";
  std::string said;

  Map result;
  EXPECT_EQ(run("localize " + at("map") + " --control " + at("feet.csv") + " --epsg 2249 --out " + at("l"), said), 0) << said;
  if (std::filesystem::exists(dir / "l")) {
    result = openMap((dir / "l").string());
    EXPECT_EQ(result.units, Units::UsSurveyFeet);
    EXPECT_NEAR((result.trajectory[1].position - result.trajectory[0].position).norm(), 30, 0.01);
  }

  map.origin.reset(), map.epsg = 0;
  saveMap(map, (dir / "local").string());
  EXPECT_EQ(run("adjust " + at("local") + " --control " + at("feet.csv") + " --epsg 2249 --out " + at("a"), said), 0) << said;
  result = openMap((dir / "a").string());
  EXPECT_EQ(result.units, Units::UsSurveyFeet);
  EXPECT_NEAR((result.trajectory[1].position - result.trajectory[0].position).norm(), 30, 0.05);

  // A map folder is not converted by way of a path file.
  EXPECT_NE(run("export " + at("map") + " --out " + at("p.csv") + " --units us-survey-feet", said), 0);
  EXPECT_NE(said.find("is not converted"), std::string::npos) << said;

  // --units says what the reference file is in: this one lies on the path only when read as feet.
  Map meters = map;
  meters.trajectory.resize(3);
  meters.trajectory[1].position = {30, 0, 0};
  meters.trajectory[2].position = {60, 0, 0}, meters.trajectory[2].time = 2;
  meters.sizes.push_back({0, 0});
  saveMap(meters, (dir / "plain").string());
  std::ofstream(dir / "ref.csv") << "time,x,y,z\n0,0,0,0\n1,98.425,0,0\n2,196.85,0,0\n";
  const std::string unix = " --clock unix";
  EXPECT_EQ(
      run("report " + at("plain") + " --out " + at("r.html") + " --reference " + at("ref.csv") + unix + " --units us-survey-feet",
          said),
      0)
      << said;
  std::stringstream page;
  page << std::ifstream(dir / "r.html").rdbuf();
  EXPECT_EQ(page.str().find("68.4"), std::string::npos);

  // The trail of a damaged map can still be written out.
  std::filesystem::remove(dir / "map" / "GlobalMap.pcd");
  run("audit " + at("map") + " --out " + at("trail.html"), said);
  EXPECT_TRUE(std::filesystem::exists(dir / "trail.html")) << said;

  // Naming the system of a placed map gives it that system's unit.
  Map nameless = meters;
  nameless.units = Units::System, nameless.origin = Eigen::Vector3d(775000, 2960000, 0);
  saveMap(nameless, (dir / "nameless").string());
  EXPECT_EQ(run("export " + at("nameless") + " --out " + at("n.ply") + " --epsg 2249 --units us-survey-feet", said), 0) << said;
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

TEST(Units, ANumberLeftAloneKeepsItsMeters) {
  const double foot = 1200.0 / 3937;
  EXPECT_EQ(fromBox(16.4, 5, foot, 1), 5);  // 5 m shows as 16.4 US ft
  EXPECT_DOUBLE_EQ(fromBox(20, 5, foot, 1), 20 * foot);
}

TEST(UnitsCommandLine, TypedLengthsAreInTheMapsUnit) {
  const auto dir = std::filesystem::temp_directory_path() / "lio_units_cli3";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const auto at = [&](const char* name) { return "\"" + (dir / name).string() + "\""; };
  Map map;
  map.units = Units::UsSurveyFeet;
  map.cloud.reset(new MapCloud);
  pcl::PointXYZI near;
  near.x = 2, near.y = 0, near.z = 0;  // 6.6 US ft from the scanner
  map.cloud->push_back(near);
  near.x = near.y = 50;
  map.cloud->push_back(near);
  map.trajectory.resize(3);
  for (int k = 0; k < 3; ++k) map.trajectory[k].position = {30.0 * k, 0, 0}, map.trajectory[k].time = k;
  map.sizes = {{2, 0}, {0, 0}, {0, 0}};
  map.epsg = 2249, map.origin = Eigen::Vector3d(775000, 2960000, 0) * (1200.0 / 3937);
  saveMap(map, (dir / "map").string());
  std::string said;

  EXPECT_EQ(run("clean " + at("map") + " --self-box -7,7,-7,7,-7,7 --moving no --out " + at("c"), said), 0) << said;
  EXPECT_NE(said.find("removed 1 of 2"), std::string::npos) << said;
  EXPECT_EQ(run("clean " + at("map") + " --self-box -3,3,-3,3,-3,3 --moving no --out " + at("d"), said), 0) << said;
  EXPECT_NE(said.find("removed 0 of 2"), std::string::npos) << said;

  std::ofstream(dir / "ref.csv") << "time,x,y,z\n0,775000,2960000,0\n1,775098.425,2960000,0\n2,775196.85,2960000,0\n";
  EXPECT_EQ(run("compare " + at("map") + " " + at("ref.csv") + " --clock unix --epsg 2249 --antenna 0,0,10", said), 0) << said;
  EXPECT_NE(said.find("10.000"), std::string::npos) << said;
  EXPECT_EQ(said.find("32.808"), std::string::npos) << said;

  map.landmarks = {{"A", {{0, {0, 0, 0}}}, {}}};
  map.landmarks[0].surveyed = *map.origin, map.landmarks[0].check = true;
  map.landmarks[0].horizontal = map.landmarks[0].vertical = false;
  saveMap(map, (dir / "checked").string());
  EXPECT_EQ(run("report " + at("checked") + " --out " + at("r.html") + " --survey-accuracy 1,2", said), 0) << said;
  std::stringstream page;
  page << std::ifstream(dir / "r.html").rdbuf();
  const auto where = page.str().find("own survey is included");
  ASSERT_NE(where, std::string::npos);
  EXPECT_NE(page.str().substr(where, 120).find("1.000 US ft"), std::string::npos) << page.str().substr(where, 120);
  std::filesystem::remove_all(dir);
}

TEST(Units, FeetSurveyReportStatesTheMethodInFeet) {
  Map map;
  map.units = Units::UsSurveyFeet;
  map.cloud.reset(new MapCloud);
  map.cloud->push_back({});
  map.trajectory.resize(2);
  map.trajectory[1].position = {30, 0, 0}, map.trajectory[1].time = 1;
  map.sizes = {{1, 0}, {0, 0}};
  map.origin = Eigen::Vector3d(775000, 2960000, 0);
  map.landmarks = {{"A", {{0, {0, 0, 0}}}, {}}, {"B", {{1, {0, 0, 0}}}, {}}};
  map.landmarks[0].surveyed = *map.origin, map.landmarks[1].surveyed = *map.origin + Eigen::Vector3d(30, 0, 0);
  map.landmarks[0].used = map.landmarks[1].used = true;
  const std::string page = surveyReport(map, {});
  ASSERT_NE(page.find("Method of adjustment"), std::string::npos);
  EXPECT_EQ(page.find("meters"), std::string::npos) << page.substr(page.find("meters") - 150, 250);
  EXPECT_NE(page.find("0.3048 × step in US ft"), std::string::npos);
}

TEST(Units, AForcedClosureSaysTheMapsUnit) {
  const ForcedClosure closed{ForcedClosure::ClearMatch, 1};
  EXPECT_NE(describe(closed).find("1.00 m"), std::string::npos) << describe(closed);
  EXPECT_NE(describe(closed, unitOf(Units::UsSurveyFeet, 0)).find("3.28 US ft"), std::string::npos);
}
