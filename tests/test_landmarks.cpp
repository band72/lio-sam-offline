#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "lio_sam_offline/map_io.hpp"
#include "../src/platform.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

class Landmarks : public testing::Test {
 protected:
  fs::path dir = fs::temp_directory_path() / ("lio_marks_" + std::to_string(lio_sam_offline::platform::processId()));
  Map map = makeMap({{100, {0, 0, 0}, {0, 0, 0}}, {101, {5, 1, 0.5}, {0.1, -0.2, 1.5}}, {102, {9, 4, 1}, {0.3, 0.2, 3}}},
                    {{1, 2, 3}, {4, 5, 6}}, {{7, 0, 1}, {-3, 2, 0}, {0, 8, 1}});
  void SetUp() override { fs::create_directories(dir); }
  void TearDown() override { fs::remove_all(dir); }
  std::string at(const std::string& name) { return (dir / name).string(); }
  std::vector<Landmark> parse(const std::string& text) {
    std::ofstream(at("in.csv")) << text;
    return readLandmarks(at("in.csv"));
  }
  std::string text(const std::string& name) {
    std::stringstream s;
    s << std::ifstream(at(name)).rdbuf();
    return s.str();
  }
};

TEST_F(Landmarks, PoseTurnsRollThenPitchThenYaw) {
  const TrajectoryPoint p{0, {1, 2, 3}, {0, 0, M_PI / 2}};
  EXPECT_LT((p.transform() * Eigen::Vector3d(1, 0, 0) - Eigen::Vector3d(1, 3, 3)).norm(), 1e-12);
  const TrajectoryPoint q{0, {0, 0, 0}, {M_PI / 2, 0, M_PI / 2}};
  EXPECT_LT((q.transform() * Eigen::Vector3d(0, 1, 0) - Eigen::Vector3d(0, 0, 1)).norm(), 1e-12);
}
TEST_F(Landmarks, EveryPointKnowsWhereItWasSeenFrom) {
  for (std::size_t i = 0; i < map.cloud->size(); ++i) {
    const Sighting s = sightingOf(map, i);
    EXPECT_EQ(s.keyframe, i < 6 ? i / 2 : (i - 6) / 3);
    EXPECT_LT((positionOf(map, s) - (*map.cloud)[i].getVector3fMap().cast<double>()).norm(), 1e-4);
  }
  EXPECT_LT((sightingOf(map, 3).local - Eigen::Vector3d(4, 5, 6)).norm(), 1e-5);
  EXPECT_THROW(sightingOf(map, map.cloud->size()), std::runtime_error);
}
TEST_F(Landmarks, MapWithoutKeyframeSizesRefusesSightings) {
  map.sizes.clear();
  EXPECT_THROW(sightingOf(map, 0), std::runtime_error);
}

TEST_F(Landmarks, FolderKeepsEverything) {
  map.origin = {500000, 4600000, 200};
  map.landmarks = {{"corner A", {sightingOf(map, 3), sightingOf(map, 5)}, Eigen::Vector3d(500012.345, 4600001.234, 201.5)},
                   {"tie", {sightingOf(map, 7)}, {}},
                   {"later", {}, Eigen::Vector3d(1, 2, 3)}};
  saveMap(map, at("saved"));
  const Map m = openMap(at("saved"));
  ASSERT_EQ(m.sizes.size(), 3u);
  EXPECT_EQ(m.sizes[1].corners, 2u);
  EXPECT_EQ(m.sizes[1].surfaces, 3u);
  EXPECT_NEAR(m.trajectory[1].rollPitchYaw.y(), -0.2, 1e-6);
  ASSERT_TRUE(m.origin);
  EXPECT_EQ(*m.origin, *map.origin);
  ASSERT_EQ(m.landmarks.size(), 3u);
  EXPECT_EQ(m.landmarks[0].name, "corner A");
  ASSERT_EQ(m.landmarks[0].seen.size(), 2u);
  EXPECT_EQ(m.landmarks[0].seen[1].keyframe, 2u);
  EXPECT_LT((m.landmarks[0].seen[1].local - Eigen::Vector3d(4, 5, 6)).norm(), 1e-4);
  EXPECT_LT((*m.landmarks[0].surveyed - Eigen::Vector3d(500012.345, 4600001.234, 201.5)).norm(), 1e-6);
  EXPECT_FALSE(m.landmarks[1].surveyed);
  EXPECT_TRUE(m.landmarks[2].seen.empty());
}
TEST_F(Landmarks, FolderWithoutOriginHasNone) {
  saveMap(map, at("saved"));
  EXPECT_FALSE(openMap(at("saved")).origin);
}
TEST_F(Landmarks, FolderWithWrongOrMissingSizesStillOpens) {
  saveMap(map, at("saved"));
  std::ofstream(at("saved/keyframes.csv")) << "corners,surfaces\n2,3\n2,3\n2,4\n";
  EXPECT_TRUE(openMap(at("saved")).sizes.empty());
  fs::remove(at("saved/keyframes.csv"));
  EXPECT_TRUE(openMap(at("saved")).sizes.empty());
  EXPECT_EQ(openMap(at("saved")).cloud->size(), 15u);
}

TEST_F(Landmarks, ReadsSurveyedPoints) {
  for (const char* csv : {"name,x,y,z\nA,500000.123,4600000.5,12\nB,1,2,3\n", "A, 500000.123, 4600000.5, 12\r\n\r\nB,1,2,3"}) {
    const auto l = parse(csv);
    ASSERT_EQ(l.size(), 2u) << csv;
    EXPECT_EQ(l[0].name, "A");
    EXPECT_NEAR(l[0].surveyed->x(), 500000.123, 1e-9);
    EXPECT_EQ(l[1].surveyed->z(), 3);
  }
}
TEST_F(Landmarks, BadCsvNamesTheLine) {
  for (const char* csv :
       {"A,1,2,3\nB,1,x,3\n", "A,1,2,3\nB,1\n", "A,1,2,3\nB,1,2,nan\n", "A,1,2,3\nA,4,5,6\n", "A,1,2,3\n,1,2,3\n"}) {
    try {
      parse(csv);
      FAIL() << "accepted: " << csv;
    } catch (const std::runtime_error& e) {
      EXPECT_NE(std::string(e.what()).find("line 2"), std::string::npos) << e.what();
    }
  }
  EXPECT_THROW(parse(""), std::runtime_error);
  EXPECT_THROW(readLandmarks(at("missing.csv")), std::runtime_error);
}
TEST_F(Landmarks, NamesMustFitInCsv) {
  EXPECT_NO_THROW(checkLandmarkName("Monument 12-b"));
  for (const char* bad : {"", "  ", "a,b", "a\"b", "a\nb"}) EXPECT_THROW(checkLandmarkName(bad), std::runtime_error) << bad;
}
TEST_F(Landmarks, SurveyedPointsMatchByName) {
  std::vector<Landmark> have{{"A", {{1, {1, 1, 1}}}, {}}};
  addSurveyed(have, {{"A", {}, Eigen::Vector3d(1, 2, 3)}, {"B", {{7, {0, 0, 0}}}, Eigen::Vector3d(4, 5, 6)}});
  ASSERT_EQ(have.size(), 2u);
  EXPECT_EQ(have[0].seen.size(), 1u);
  EXPECT_EQ(have[0].surveyed->y(), 2);
  EXPECT_TRUE(have[1].seen.empty());  // sightings from another map mean nothing here
}

TEST_F(Landmarks, ExportShowsErrorOnlyInSurveyCoordinates) {
  map.landmarks = {{"A", {sightingOf(map, 0)}, Eigen::Vector3d(501, 602, 3.5)}};
  EXPECT_FALSE(surveyError(map, map.landmarks[0]));
  map.origin = {500, 600, 0};
  ASSERT_TRUE(surveyError(map, map.landmarks[0]));
  EXPECT_NEAR(*surveyError(map, map.landmarks[0]), 0.5, 1e-4);
  writeLandmarks(map, at("out.csv"));
  EXPECT_EQ(text("out.csv").substr(0, 120).rfind("name,x,y,z,survey_x,survey_y,survey_z,error,", 0), 0u);
  EXPECT_NE(text("out.csv").find("A,501.0000,602.0000,3.0000,501.0000,602.0000,3.5000,0.5000,"), std::string::npos)
      << text("out.csv");
}
TEST_F(Landmarks, ExportsTrajectoryInFullCoordinates) {
  map.origin = {500000, 4600000, 0};
  map.trajectory[1].time = 1573567236.123456;
  exportTrajectory(map, at("path.csv"));
  std::istringstream lines(text("path.csv"));
  std::string line;
  std::getline(lines, line);
  EXPECT_EQ(line, "time,x,y,z,roll,pitch,yaw");
  std::getline(lines, line);
  std::getline(lines, line);
  EXPECT_EQ(line, "1573567236.123456,500005.0000,4600001.0000,0.5000,0.100000,-0.200000,1.500000");
  EXPECT_THROW(exportTrajectory(map, at("no/path.csv")), std::runtime_error);
  map.trajectory.clear();
  EXPECT_THROW(exportTrajectory(map, at("none.csv")), std::runtime_error);
}

TEST_F(Landmarks, HeightCanBeLeftOut) {
  const std::string path = at("flat.csv");
  std::ofstream(path) << "name,x,y,z\nA,1,2\nB,3,4,\nC,5,6,7\n";
  auto l = readLandmarks(path);
  ASSERT_EQ(l.size(), 3u);
  EXPECT_FALSE(l[0].hasHeight);
  EXPECT_FALSE(l[1].hasHeight);
  EXPECT_TRUE(l[2].hasHeight);
  EXPECT_EQ(l[1].surveyed->y(), 4);

  map = makeMap({{0, {0, 0, 5}, {0, 0, 0}}, {1, {1, 0, 5}, {0, 0, 0}}}, {{0, 0, 0}}, {{0, 1, 0}});
  map.origin = Eigen::Vector3d::Zero();
  l[0].seen = {sightingOf(map, 0)};
  map.landmarks = l;
  EXPECT_NEAR(*surveyError(map, l[0]), std::sqrt(5.0), 1e-6);  // horizontal only
  writeLandmarks(map, path);
  const auto again = readLandmarks(path);
  ASSERT_EQ(again.size(), 3u);
  EXPECT_FALSE(again[0].hasHeight);
  EXPECT_EQ(again[0].surveyed->x(), 1);
  EXPECT_EQ(again[0].seen.size(), 1u);
  EXPECT_TRUE(again[2].hasHeight);
  EXPECT_EQ(again[2].surveyed->z(), 7);

  auto have = again;
  addSurveyed(have, {{"C", {}, Eigen::Vector3d(8, 9, 0), false}});
  EXPECT_FALSE(have[2].hasHeight);
}

TEST_F(Landmarks, EachPartCanBeLeftOut) {
  const std::string path = at("parts.csv");
  std::ofstream(path) << "A,1,2,3,horizontal\nB,1,2,3,vertical\nC,1,2,3,control\nD,1,2,3,check\nE,1,2,,horizontal\n";
  auto l = readLandmarks(path);
  ASSERT_EQ(l.size(), 5u);
  EXPECT_TRUE(correctsHorizontal(l[0]) && !correctsHeight(l[0]));
  EXPECT_TRUE(!correctsHorizontal(l[1]) && correctsHeight(l[1]));
  EXPECT_TRUE(correctsHorizontal(l[2]) && correctsHeight(l[2]));
  EXPECT_TRUE(l[3].check && !correctsHorizontal(l[3]) && !correctsHeight(l[3]));
  EXPECT_TRUE(correctsHorizontal(l[4]) && !correctsHeight(l[4]));

  map = makeMap({{0, {0, 0, 0}, {0, 0, 0}}, {1, {1, 0, 0}, {0, 0, 0}}}, {{0, 0, 0}}, {{0, 1, 0}});
  map.origin = Eigen::Vector3d::Zero();
  for (auto& o : l) o.seen = {sightingOf(map, 0)};
  map.landmarks = l;
  EXPECT_NEAR(*surveyError(map, l[0]), std::sqrt(5.0), 1e-6);
  EXPECT_NEAR(*surveyError(map, l[1]), 3, 1e-6);
  EXPECT_NEAR(*surveyError(map, l[3]), std::sqrt(14.0), 1e-6);
  EXPECT_NEAR(surveyOffset(map, l[0])->z(), -3, 1e-6);  // left out, but known
  writeLandmarks(map, path);
  const auto again = readLandmarks(path);
  ASSERT_EQ(again.size(), 5u);
  for (std::size_t i = 0; i < 4; ++i) EXPECT_STREQ(useOf(again[i]), useOf(l[i])) << i;

  for (const char* bad : {"A,1,2,,vertical\n", "A,1,2,3,sideways\n"}) {
    std::ofstream(path) << bad;
    EXPECT_THROW(readLandmarks(path), std::runtime_error) << bad;
  }
}
TEST_F(Landmarks, ChangingAPartMeansAdjustingAgain) {
  Landmark l{"A", {}, Eigen::Vector3d(1, 2, 3)};
  l.used = true;
  setCorrections(l, true, true);
  EXPECT_TRUE(l.used);
  setCorrections(l, true, false);
  EXPECT_FALSE(l.used);
  setCorrections(l, false, false);
  EXPECT_TRUE(l.check && l.horizontal && l.vertical);  // all of a check point's error counts
  setCorrections(l, false, true);
  EXPECT_TRUE(!l.check && !l.horizontal && l.vertical);
  l.hasHeight = false;
  setCorrections(l, false, true);
  EXPECT_TRUE(l.check);  // nothing left to correct

  std::vector<Landmark> have{{"B", {}, Eigen::Vector3d(1, 2, 3)}};
  have[0].used = true;
  auto from = have;
  addSurveyed(have, from);
  EXPECT_TRUE(have[0].used);
  setCorrections(from[0], true, false);
  addSurveyed(have, from);
  EXPECT_FALSE(have[0].used || have[0].vertical);
}
