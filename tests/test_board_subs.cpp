#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <sstream>

#include "board_report.hpp"
#include "lines.hpp"
#include "submittal.hpp"
#include "verify.hpp"

using namespace lio_sam_offline;
using V = Eigen::Vector3d;

namespace {

void add(MapCloud& c, double x, double y, double z) {
  pcl::PointXYZI p;
  p.x = float(x), p.y = float(y), p.z = float(z);
  c.push_back(p);
}

// Ground, two 6 m walls 4 m high that meet at (10, 5), and a pole 3 m high at (25, 5).
MapCloud corner(bool built = true) {
  MapCloud c;
  for (double x = 0; x < 30; x += 0.25)
    for (double y = 0; y < 14; y += 0.25) add(c, x, y, 0);
  if (!built) return c;
  for (double z = 0.05; z < 4.01; z += 0.15) {
    for (double s = 0; s < 6; s += 0.03) add(c, 10 - s, 5, z), add(c, 10, 5 + s, z);
    if (z < 3.01)
      for (int i = 0; i < 24; ++i) add(c, 25 + 0.1 * std::cos(i * M_PI / 12), 5 + 0.1 * std::sin(i * M_PI / 12), z);
  }
  return c;
}

std::vector<Segment> ofKind(const std::vector<Segment>& all, SegmentKind kind) {
  std::vector<Segment> out;
  for (const auto& s : all)
    if (s.kind == kind) out.push_back(s);
  return out;
}

}  // namespace

TEST(BoardSubs, FindsTheLinesOfAHouseCornerAndAPole) {
  const auto lines = linesOf(corner());
  EXPECT_EQ(ofKind(lines, SegmentKind::Ground).size(), 2u);
  EXPECT_EQ(ofKind(lines, SegmentKind::Top).size(), 2u);
  const auto edges = ofKind(lines, SegmentKind::Corner);
  ASSERT_EQ(edges.size(), 1u);
  EXPECT_LT((edges[0].a - V(10, 5, 0)).norm(), 0.06);
  EXPECT_LT((edges[0].b - V(10, 5, 4)).norm(), 0.2);
  const auto poles = ofKind(lines, SegmentKind::Pole);
  ASSERT_EQ(poles.size(), 1u);
  EXPECT_LT((poles[0].a - V(25, 5, 0)).norm(), 0.06);
  EXPECT_NEAR(poles[0].b.z(), 3, 0.2);
  for (const auto& s : ofKind(lines, SegmentKind::Ground)) EXPECT_NEAR((s.b - s.a).norm(), 6, 0.2);
}

TEST(BoardSubs, OpenGroundHasNoLines) { EXPECT_TRUE(linesOf(corner(false)).empty()); }

TEST(BoardSubs, AClumpOfBushesHasNoWalls) {
  MapCloud c = corner(false);
  std::mt19937 random(7);
  std::uniform_real_distribution<double> x(10, 14), y(5, 8), z(0.3, 2.0);
  for (int i = 0; i < 40000; ++i) add(c, x(random), y(random), z(random));
  EXPECT_TRUE(linesOf(c).empty()) << linesOf(c).size();
}

TEST(BoardSubs, WritesLinesAsPlyEdgesInFullCoordinates) {
  const auto path = (std::filesystem::temp_directory_path() / "board_subs_lines.ply").string();
  writeLines({{V(1, 2, 3), V(4, 2, 3), SegmentKind::Ground}}, V(436500, 3352200, 0), 32617, path);
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_NE(text.str().find("element edge 1"), std::string::npos) << text.str();
  EXPECT_NE(text.str().find("property double x"), std::string::npos);
  EXPECT_NE(text.str().find("comment EPSG 32617"), std::string::npos);
  EXPECT_NE(text.str().find("436501.0000 3352202.0000 3.0000"), std::string::npos);
  std::filesystem::remove(path);
}

namespace {

// One keyframe at the origin of a map with survey coordinates, and check points that the map has where `offsets` says.
Map surveyed(const std::vector<V>& offsets) {
  Map map;
  map.cloud = corner().makeShared();
  map.sizes = {{0, std::uint32_t(map.cloud->size())}};
  map.trajectory = {{0, V::Zero()}};
  map.origin = V(436500, 3352200, 0);
  for (std::size_t i = 0; i < offsets.size(); ++i) {
    Landmark l;
    l.name = "CK" + std::to_string(i + 1);
    const V at(2.0 * double(i), 1, 0);
    l.seen = {{0, at + offsets[i]}};
    l.surveyed = at + *map.origin;
    l.check = true;
    map.landmarks.push_back(l);
  }
  return map;
}

const std::vector<V> kOffsets = {V(0.03, 0.04, 0.02), V(-0.03, 0.04, -0.02), V(0.03, -0.04, 0.02), V(-0.03, -0.04, -0.02)};

bool says(const Verification& v, const std::string& text) {
  for (const auto& d : v.deficiencies)
    if ((d.what + " " + d.where).find(text) != std::string::npos) return true;
  return false;
}

Landmark point(const std::string& name, const V& at, bool check = true) {
  Landmark l;
  l.name = name;
  l.surveyed = at + V(436500, 3352200, 0);
  l.check = check;
  return l;
}

}  // namespace

TEST(BoardSubs, StatesTheAccuracyFromTheCheckPoints) {
  const Map map = surveyed(kOffsets);
  const auto v = verify(map, map.landmarks, {});
  EXPECT_NEAR(v.check.x, 0.03, 1e-6);
  EXPECT_NEAR(v.check.y, 0.04, 1e-6);
  EXPECT_NEAR(v.check.horizontal, 0.05, 1e-6);
  EXPECT_NEAR(v.check.height, 0.02, 1e-6);
  EXPECT_EQ(v.classH, 5);
  EXPECT_EQ(v.classV, 2);
  EXPECT_NEAR(v.nssdaH, 2.4477 * 0.035, 1e-6);
  EXPECT_NEAR(v.nssdaV, 1.96 * 0.02, 1e-6);
  EXPECT_EQ(v.verdict, Verdict::Measured);
  EXPECT_TRUE(says(v, "30"));  // too few check points
  EXPECT_EQ(v.points.size(), 4u);
}

TEST(BoardSubs, PassesOrFailsATarget) {
  const Map map = surveyed(kOffsets);
  EXPECT_EQ(verify(map, {}, {0.05, 0.03, 0, 0}).verdict, Verdict::Meets);
  const auto missed = verify(map, {}, {0.04, 0.03, 0, 0});
  EXPECT_EQ(missed.verdict, Verdict::Misses);
  EXPECT_TRUE(says(missed, "Horizontal"));
  // The survey's own error counts: hypot(5, 3) is 5.8 cm.
  EXPECT_EQ(verify(map, {}, {0.05, 0.03, 0.03, 0}).verdict, Verdict::Misses);
}

TEST(BoardSubs, IsNotVerifiedWithoutIndependentCheckPoints) {
  EXPECT_EQ(verify(surveyed({}), {}, {0.05, 0.03, 0, 0}).verdict, Verdict::NotVerified);
  Map used = surveyed(kOffsets);
  for (auto& l : used.landmarks) l.check = false, l.used = true;
  const auto v = verify(used, {}, {});
  EXPECT_EQ(v.verdict, Verdict::NotVerified);
  EXPECT_TRUE(says(v, "No independent check points"));
  Map local = surveyed(kOffsets);
  local.origin.reset();
  const auto w = verify(local, local.landmarks, {});
  EXPECT_EQ(w.verdict, Verdict::NotVerified);
  EXPECT_TRUE(says(w, "survey coordinates"));
}

TEST(BoardSubs, LeavesOutACheckPointThatShapedThePath) {
  Map map = surveyed(kOffsets);
  map.history.placedBy = {{"CK1", map.landmarks[0].surveyed, true}};
  const auto v = verify(map, {}, {});
  EXPECT_EQ(v.check.points, 3u);
  EXPECT_TRUE(says(v, "CK1"));
}

TEST(BoardSubs, ReportsCoordinatesThatDifferFromTheSubmittedOnes) {
  const Map map = surveyed(kOffsets);
  auto submitted = map.landmarks;
  submitted[1].surveyed->x() += 0.01;
  EXPECT_FALSE(says(verify(map, map.landmarks, {}), "differ"));
  const auto v = verify(map, submitted, {});
  EXPECT_TRUE(says(v, "differ"));
  EXPECT_TRUE(says(v, "CK2"));
}

TEST(BoardSubs, FindsAnUnmarkedCorner) {
  const auto near = verify(surveyed({}), {point("near", V(10.2, 5.1, 0)), point("far", V(12, 5, 0))}, {});
  ASSERT_EQ(near.points.size(), 2u);
  EXPECT_TRUE(near.points[0].automatic);
  ASSERT_TRUE(near.points[0].offset);
  EXPECT_LT(near.points[0].offset->head<2>().norm(), 0.25);
  EXPECT_GT(near.points[0].offset->head<2>().norm(), 0.18);
  EXPECT_FALSE(near.points[1].offset);
  EXPECT_EQ(near.check.points, 1u);
  EXPECT_TRUE(says(near, "far"));
}

namespace {

namespace fs = std::filesystem;

std::string contents(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

std::map<std::string, std::string> everything(const fs::path& folder) {
  std::map<std::string, std::string> out;
  for (const auto& e : fs::recursive_directory_iterator(folder))
    if (e.is_regular_file()) out[e.path().string()] = contents(e.path());
  return out;
}

void write(const fs::path& p, const std::string& text) {
  fs::create_directories(p.parent_path());
  std::ofstream(p, std::ios::binary) << text;
}

// Two submittals and one that cannot be opened. The first has more of what is asked for.
fs::path threeSubmittals() {
  static int count = 0;
  const fs::path in = fs::temp_directory_path() / ("board_subs_in_" + std::to_string(getpid()) + "_" + std::to_string(++count));
  fs::remove_all(in);
  Map map = surveyed(kOffsets);
  map.trajectory.push_back({1, V(1, 0, 0)});
  map.sizes = {{100, map.sizes[0].surfaces - 100}, {0, 0}};
  fs::create_directories(in / "alpha");
  fs::create_directories(in / "beta");
  saveMap(map, (in / "alpha" / "map").string());
  saveMap(map, (in / "beta").string());
  std::string csv = "name,x,y,z,use\n";
  for (const auto& l : map.landmarks) {
    char line[160];
    std::snprintf(line, sizeof line, "%s,%.4f,%.4f,%.4f,check\n", l.name.c_str(), l.surveyed->x(), l.surveyed->y(),
                  l.surveyed->z());
    csv += line;
  }
  write(in / "alpha" / "control-points.csv", csv);
  write(in / "alpha" / "board-subs.yaml", "project: Alpha <Park>\ntarget_horizontal_cm: 4\ntarget_vertical_cm: 3\n");
  write(in / "alpha" / "imagery" / "front.jpg", "x");
  write(in / "alpha" / "metadata.txt", "datum");
  write(in / "alpha" / "true-trajectory.csv", "time,x,y,z\n");  // not the adjusted one
  write(in / "broken" / "GlobalMap.pcd", "not a cloud");
  return in;
}

}  // namespace

TEST(BoardSubs, RunsThroughAFolderOfSubmittalsWithoutChangingIt) {
  const auto in = threeSubmittals();
  const fs::path out = in.string() + "_out";
  fs::remove_all(out);
  const auto before = everything(in);
  const auto summary = runBoardSubs(in.string(), out.string());
  EXPECT_EQ(everything(in), before);
  ASSERT_EQ(summary.results.size(), 3u);
  EXPECT_EQ(summary.results[0].name, "alpha");
  EXPECT_EQ(summary.results[0].verification.verdict, Verdict::Misses);
  EXPECT_EQ(summary.results[1].verification.verdict, Verdict::Measured);
  EXPECT_TRUE(summary.results[2].failed());
  const auto csv = contents(out / "summary.csv");
  EXPECT_EQ(std::count(csv.begin(), csv.end(), '\n'), 4) << csv;
  EXPECT_NE(csv.find("broken,failed"), std::string::npos) << csv;
  for (const char* name : {"board-report.html", "edges-and-lines.ply", "edge-points.ply", "survey-report.html",
                           "trajectory-adjusted.csv", "cloud.las"})
    EXPECT_TRUE(fs::exists(out / "alpha" / name)) << name;
  EXPECT_FALSE(fs::exists(out / "alpha" / "trajectory-before.csv"));
  EXPECT_TRUE(fs::exists(out / "broken" / "board-report.html"));
  EXPECT_TRUE(fs::exists(out / "summary.html"));
  const auto report = contents(out / "alpha" / "board-report.html");
  EXPECT_NE(report.find("Alpha &lt;Park&gt;"), std::string::npos);
  EXPECT_NE(report.find("ASPRS"), std::string::npos);
  EXPECT_NE(report.find("NSSDA"), std::string::npos);
  EXPECT_NE(report.find("Certification"), std::string::npos);
  std::map<std::string, bool> has;
  for (const auto& item : summary.results[0].items) has[item.name] = !item.found.empty();
  EXPECT_TRUE(has["Control and check points (CSV)"]);
  EXPECT_TRUE(has["Imagery"]);
  EXPECT_TRUE(has["Datum and metadata statement"]);
  EXPECT_TRUE(has["Audit trail"]);
  EXPECT_FALSE(has["Certification"]);
  EXPECT_FALSE(has["Adjusted trajectory (CSV)"]);
  EXPECT_FALSE(has["3D edges and lines (PLY)"]);
  fs::remove_all(in), fs::remove_all(out);
}

TEST(BoardSubs, RefusesAnOutputFolderThatHoldsFilesAndSkipsItsOwnOutput) {
  const auto in = threeSubmittals();
  write(in / "out" / "keep.txt", "x");
  EXPECT_THROW(runBoardSubs(in.string(), (in / "out").string()), std::runtime_error);
  fs::remove_all(in / "out");
  runBoardSubs(in.string(), (in / "checked").string());
  EXPECT_EQ(submittalsIn(in.string()).size(), 3u);  // the output is no submittal
  fs::remove_all(in);
}

TEST(BoardSubs, TakesAFolderWithItsOwnControlFileAsOneSubmittal) {
  const auto in = threeSubmittals();
  ASSERT_EQ(submittalsIn((in / "alpha").string()).size(), 1u);
  EXPECT_EQ(submittalsIn((in / "beta").string()).size(), 1u);
  fs::remove_all(in);
}
