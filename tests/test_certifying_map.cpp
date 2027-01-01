#include <regex>
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <sstream>

#include "../src/platform.hpp"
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

TEST(CertifyingMap, FindsTheLinesOfAHouseCornerAndAPole) {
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

TEST(CertifyingMap, LaysAHalfMeterGridOnWhatWasScannedOfAWall) {
  // The wall along y = 5 has a window: no points between x = 6 and 8, from 1 to 3 m up.
  MapCloud c;
  for (const auto& p : corner()) {
    const bool window = std::abs(p.y - 5) < 0.01 && p.x > 6 && p.x < 8 && p.z > 1 && p.z < 3;
    if (!window) c.push_back(p);
  }
  const auto grid = ofKind(linesOf(c), SegmentKind::Grid);
  ASSERT_GT(grid.size(), 100u);  // 6 m by 4 m in 0.5 m squares, twice
  std::size_t inWindow = 0;
  for (const auto& s : grid) {
    EXPECT_LE((s.b - s.a).norm(), 0.51);
    const V mid = (s.a + s.b) / 2;
    EXPECT_TRUE(std::abs(mid.y() - 5) < 0.05 || std::abs(mid.x() - 10) < 0.05) << mid.transpose();
    EXPECT_LT(mid.z(), 4.05);
    inWindow += std::abs(mid.y() - 5) < 0.05 && mid.x() > 6.3 && mid.x() < 7.7 && mid.z() > 1.3 && mid.z() < 2.7;
  }
  EXPECT_EQ(inWindow, 0u);
}

TEST(CertifyingMap, OpenGroundHasNoLines) { EXPECT_TRUE(linesOf(corner(false)).empty()); }

TEST(CertifyingMap, AClumpOfBushesHasNoWalls) {
  MapCloud c = corner(false);
  std::mt19937 random(7);
  std::uniform_real_distribution<double> x(10, 14), y(5, 8), z(0.3, 2.0);
  for (int i = 0; i < 40000; ++i) add(c, x(random), y(random), z(random));
  EXPECT_TRUE(linesOf(c).empty()) << linesOf(c).size();
}

TEST(CertifyingMap, WritesLinesAsPlyEdgesInFullCoordinates) {
  const auto path = (std::filesystem::temp_directory_path() / "certifying_map_lines.ply").string();
  writeLines({{V(1, 2, 3), V(4, 2, 3), SegmentKind::Ground}}, V(436500, 3352200, 0), 32617, path);
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_NE(text.str().find("element edge 1"), std::string::npos) << text.str();
  EXPECT_NE(text.str().find("property double x"), std::string::npos);
  EXPECT_NE(text.str().find("comment EPSG 32617"), std::string::npos);
  EXPECT_NE(text.str().find("436501.0000 3352202.0000 3.0000"), std::string::npos);
  in.close();  // Windows does not remove an open file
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

// The four offsets over and over, which leaves the RMSE as it is.
std::vector<V> repeated(std::size_t count) {
  std::vector<V> out;
  for (std::size_t i = 0; i < count; ++i) out.push_back(kOffsets[i % kOffsets.size()]);
  return out;
}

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

TEST(CertifyingMap, StatesTheAccuracyFromTheCheckPoints) {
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
  EXPECT_EQ(v.verdict, Verdict::NotVerified);
  EXPECT_TRUE(says(v, "30"));  // too few check points
  EXPECT_EQ(v.points.size(), 4u);
}

TEST(CertifyingMap, APassNeedsTwentyCheckPoints) {
  const Criteria targets{0.05, 0.03, 0, 0};
  const auto few = verify(surveyed(repeated(19)), {}, targets);
  EXPECT_EQ(few.verdict, Verdict::NotVerified);
  EXPECT_TRUE(says(few, "a pass needs at least 20"));
  EXPECT_EQ(verify(surveyed(repeated(19)), {}, {}).verdict, Verdict::NotVerified);
  EXPECT_EQ(verify(surveyed(repeated(20)), {}, targets).verdict, Verdict::Meets);
  // A miss stays a miss.
  EXPECT_EQ(verify(surveyed(repeated(19)), {}, {0.04, 0.03, 0, 0}).verdict, Verdict::Misses);
}

TEST(CertifyingMap, APassNeedsTwentyOfWhatEachTargetAsksFor) {
  Map flat = surveyed(repeated(20));
  flat.landmarks[0].hasHeight = false;
  const auto noHeight = verify(flat, {}, {0.05, 0.03, 0, 0});
  EXPECT_EQ(noHeight.verdict, Verdict::NotVerified);
  EXPECT_TRUE(says(noHeight, "with a height"));
  EXPECT_EQ(verify(flat, {}, {0.05, 0, 0, 0}).verdict, Verdict::Meets);
  Map high = surveyed(repeated(20));
  high.landmarks[0].horizontal = false;
  const auto noPlace = verify(high, {}, {0.05, 0.03, 0, 0});
  EXPECT_EQ(noPlace.verdict, Verdict::NotVerified);
  EXPECT_TRUE(says(noPlace, "in x and y"));
  EXPECT_EQ(verify(high, {}, {0, 0.03, 0, 0}).verdict, Verdict::Meets);
}

TEST(CertifyingMap, PassesOrFailsATarget) {
  const Map map = surveyed(repeated(20));
  EXPECT_EQ(verify(map, {}, {0.05, 0.03, 0, 0}).verdict, Verdict::Meets);
  const auto missed = verify(map, {}, {0.04, 0.03, 0, 0});
  EXPECT_EQ(missed.verdict, Verdict::Misses);
  EXPECT_TRUE(says(missed, "Horizontal"));
  // The survey's own error counts: hypot(5, 3) is 5.8 cm.
  EXPECT_EQ(verify(map, {}, {0.05, 0.03, 0.03, 0}).verdict, Verdict::Misses);
}

TEST(CertifyingMap, IsNotVerifiedWithoutIndependentCheckPoints) {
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

TEST(CertifyingMap, LeavesOutACheckPointThatShapedThePath) {
  Map map = surveyed(kOffsets);
  map.history.placedBy = {{"CK1", map.landmarks[0].surveyed, true}};
  const auto v = verify(map, {}, {});
  EXPECT_EQ(v.check.points, 3u);
  EXPECT_TRUE(says(v, "CK1"));
}

TEST(CertifyingMap, AFeetMapIsReportedInFeetButTheClassKeepsItsName) {
  Map map = surveyed(kOffsets);
  map.units = Units::UsSurveyFeet;
  Criteria criteria;
  criteria.targetH = criteria.targetV = 0.001;
  Result r;
  r.unit = unitOf(map.units, map.epsg);
  r.criteria = criteria;
  r.verification = verify(map, map.landmarks, criteria);
  const std::string html = boardReport(r);
  EXPECT_FALSE(std::regex_search(html, std::regex("[0-9]\\.[0-9]+ cm"))) << html;
  EXPECT_NE(html.find("US ft"), std::string::npos);
}

TEST(CertifyingMap, ReportsCoordinatesThatDifferFromTheSubmittedOnes) {
  const Map map = surveyed(kOffsets);
  auto submitted = map.landmarks;
  submitted[1].surveyed->x() += 0.01;
  EXPECT_FALSE(says(verify(map, map.landmarks, {}), "differ"));
  const auto v = verify(map, submitted, {});
  EXPECT_TRUE(says(v, "differ"));
  EXPECT_TRUE(says(v, "CK2"));
}

TEST(CertifyingMap, FindsAnUnmarkedCorner) {
  // "far" is against a plain wall: no corner or pole to find, and no open ground either.
  const auto near = verify(surveyed({}), {point("near", V(10.2, 5.1, 0)), point("far", V(7, 5, 0))}, {});
  ASSERT_EQ(near.points.size(), 2u);
  EXPECT_TRUE(near.points[0].automatic);
  ASSERT_TRUE(near.points[0].offset);
  EXPECT_LT(near.points[0].offset->head<2>().norm(), 0.25);
  EXPECT_GT(near.points[0].offset->head<2>().norm(), 0.18);
  EXPECT_FALSE(near.points[1].offset);
  EXPECT_EQ(near.check.points, 1u);
  EXPECT_TRUE(says(near, "far"));
}

TEST(CertifyingMap, MeasuresTheHeightOfAPointOnOpenGround) {
  // The map has its ground at height 0; the survey says 3 cm higher.
  const auto v = verify(surveyed({}), {point("road", V(18, 10, 0.03))}, {});
  ASSERT_EQ(v.points.size(), 1u);
  ASSERT_TRUE(v.points[0].offset);
  EXPECT_NEAR(v.points[0].offset->z(), -0.03, 0.005);
  EXPECT_FALSE(v.points[0].hasFlat);  // nothing there says where it is in x and y
  EXPECT_TRUE(v.points[0].hasHeight);
  EXPECT_TRUE(v.points[0].automatic);
  EXPECT_EQ(v.check.heights, 1u);
  EXPECT_EQ(v.check.horizontals, 0u);
  EXPECT_FALSE(says(v, "road"));
}

// Wires, branches, and what trails a recording vehicle hang over the ground without standing on it.
TEST(CertifyingMap, GroundUnderSomethingOverheadIsMeasured) {
  Map map = surveyed({});
  for (double x = 17.5; x <= 18.5; x += 0.1) add(*map.cloud, x, 10, 1.7);
  map.sizes = {{0, std::uint32_t(map.cloud->size())}};
  const auto v = verify(map, {point("road", V(18, 10, 0))}, {});
  ASSERT_TRUE(v.points[0].offset);
  EXPECT_NEAR(v.points[0].offset->z(), 0, 0.005);
  EXPECT_FALSE(v.points[0].hasFlat);
}

TEST(CertifyingMap, GroundIsNotMeasuredWithoutAHeightOrBesideSomethingStanding) {
  Landmark flat = point("flat", V(18, 10, 0));
  flat.hasHeight = false;
  const auto v = verify(surveyed({}), {flat, point("wall", V(7, 5.2, 0)), point("nowhere", V(60, 60, 0))}, {});
  for (const auto& p : v.points) EXPECT_FALSE(p.offset) << p.name;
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
  const fs::path in =
      fs::temp_directory_path() / ("certifying_map_in_" + std::to_string(platform::processId()) + "_" + std::to_string(++count));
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
  write(in / "alpha" / "certifying-map.yaml", "project: Alpha <Park>\ntarget_horizontal_cm: 4\ntarget_vertical_cm: 3\n");
  write(in / "alpha" / "imagery" / "front.jpg", "x");
  write(in / "alpha" / "metadata.txt", "datum");
  write(in / "alpha" / "true-trajectory.csv", "time,x,y,z\n");  // not the adjusted one
  write(in / "broken" / "GlobalMap.pcd", "not a cloud");
  return in;
}

}  // namespace

TEST(CertifyingMap, RunsThroughAFolderOfSubmittalsWithoutChangingIt) {
  const auto in = threeSubmittals();
  const fs::path out = in.string() + "_out";
  fs::remove_all(out);
  const auto before = everything(in);
  const auto summary = runCertifyingMap(in.string(), out.string());
  EXPECT_EQ(everything(in), before);
  ASSERT_EQ(summary.results.size(), 3u);
  EXPECT_EQ(summary.results[0].name, "alpha");
  EXPECT_EQ(summary.results[0].verification.verdict, Verdict::Misses);
  EXPECT_EQ(summary.results[1].verification.verdict, Verdict::NotVerified);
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

TEST(CertifyingMap, RefusesAnOutputFolderThatHoldsFilesAndSkipsItsOwnOutput) {
  const auto in = threeSubmittals();
  write(in / "out" / "keep.txt", "x");
  EXPECT_THROW(runCertifyingMap(in.string(), (in / "out").string()), std::runtime_error);
  fs::remove_all(in / "out");
  runCertifyingMap(in.string(), (in / "checked").string());
  EXPECT_EQ(submittalsIn(in.string()).size(), 3u);  // the output is no submittal
  fs::remove_all(in);
}

TEST(CertifyingMap, TakesAFolderWithItsOwnControlFileAsOneSubmittal) {
  const auto in = threeSubmittals();
  ASSERT_EQ(submittalsIn((in / "alpha").string()).size(), 1u);
  EXPECT_EQ(submittalsIn((in / "beta").string()).size(), 1u);
  fs::remove_all(in);
}

// What the review found: each of these once gave a false result or lost a submittal.

TEST(CertifyingMapReview, AControlPointUnderAnotherNameIsNotAnIndependentCheck) {
  Map map = surveyed(kOffsets);
  map.history.placedBy = {{"CK1", map.landmarks[0].surveyed, true}};
  map.landmarks.erase(map.landmarks.begin() + 1, map.landmarks.end());
  map.landmarks[0].check = false;
  Landmark renamed = map.landmarks[0];
  renamed.name = "X-CK1", renamed.check = true, renamed.seen.clear();
  renamed.surveyed->x() += 0.01;  // and rounded
  const auto v = verify(map, {renamed}, {});
  EXPECT_EQ(v.check.points, 0u);
  EXPECT_EQ(v.points.size(), 1u);
  EXPECT_TRUE(says(v, "X-CK1"));
}

TEST(CertifyingMapReview, TheSameMarkIsCountedOnce) {
  const Map map = surveyed(kOffsets);
  auto submitted = map.landmarks;
  submitted[0].name = "ck1", submitted[1].name = "CK-2", submitted[1].seen.clear();
  const auto v = verify(map, submitted, {});
  EXPECT_EQ(v.points.size(), 4u);
  EXPECT_EQ(v.check.points, 4u);
  EXPECT_TRUE(says(v, "names"));
  auto twice = map.landmarks;
  twice.push_back(point("again", *twice[2].surveyed - V(436500, 3352200, 0)));
  EXPECT_EQ(verify(map, twice, {}).points.size(), 4u);
}

TEST(CertifyingMapReview, IsNotVerifiedWhileCheckPointsAreUnmeasured) {
  const Map map = surveyed(kOffsets);
  auto submitted = map.landmarks;
  submitted.push_back(point("lost", V(200, 200, 0)));
  const auto v = verify(map, submitted, {0.05, 0.03, 0, 0});
  EXPECT_EQ(v.verdict, Verdict::NotVerified);
  EXPECT_EQ(v.unmeasured, 1u);
}

TEST(CertifyingMapReview, SaysWhenTheCsvCallsACheckPointWhatTheMapUsedAsControl) {
  Map map = surveyed(kOffsets);
  auto submitted = map.landmarks;
  map.landmarks[0].check = false, map.landmarks[0].used = true;
  const auto v = verify(map, submitted, {});
  EXPECT_EQ(v.check.points, 3u);
  EXPECT_TRUE(says(v, "used them as control"));
  EXPECT_TRUE(v.points[0].check);
}

namespace {

// The submittal "alpha" of threeSubmittals() alone, with `file` holding `text` added.
Summary runWith(const std::string& file, const std::string& text, std::string* report = nullptr) {
  const auto in = threeSubmittals();
  if (!file.empty()) write(in / "alpha" / file, text);
  const fs::path out = in.string() + "_out";
  fs::remove_all(out);
  auto summary = runCertifyingMap((in / "alpha").string(), out.string());
  if (report) *report = contents(out / "alpha" / "board-report.html");
  fs::remove_all(in), fs::remove_all(out);
  return summary;
}

bool mentions(const Result& r, const std::string& text) {
  for (const auto& p : r.problems)
    if (p.find(text) != std::string::npos) return true;
  return says(r.verification, text);
}

}  // namespace

TEST(CertifyingMapReview, SaysWhyAControlFileCannotBeRead) {
  const auto summary = runWith("check-more.csv", "name;x;y;z\nA;1;2;3\n");
  EXPECT_TRUE(mentions(summary.results[0], "check-more.csv"));
  EXPECT_FALSE(mentions(summary.results[0], "certifying_map_in_"));  // the file's name, not where the computer keeps it
}

TEST(CertifyingMapReview, RefusesColumnsThatAreNorthingFirst) {
  const auto summary = runWith("check-north.csv", "name,northing,easting,height\nA,3352200,436500,0\n");
  EXPECT_TRUE(mentions(summary.results[0], "check-north.csv"));
  EXPECT_EQ(summary.results[0].verification.points.size(), 4u);
}

TEST(CertifyingMapReview, SaysWhenTwoControlFilesDisagree) {
  const auto summary = runWith("control-z.csv", "name,x,y,z,use\nCK1,436500.5,3352201,0,check\n");
  EXPECT_TRUE(mentions(summary.results[0], "control-z.csv"));
}

TEST(CertifyingMapReview, ReviewsASubmittalThatEnclosesAnEarlierReport) {
  const auto in = threeSubmittals();
  write(in / "alpha" / "board-report.html", "earlier");
  EXPECT_EQ(submittalsIn(in.string()).size(), 3u);
  fs::remove_all(in);
}

TEST(CertifyingMapReview, ALockedFolderFailsAlone) {
#ifdef _WIN32
  GTEST_SKIP() << "std::filesystem cannot lock a folder on Windows";
#else
  if (geteuid() == 0) GTEST_SKIP() << "root reads everything";
#endif
  const auto in = threeSubmittals();
  fs::create_directories(in / "locked");
  fs::permissions(in / "locked", fs::perms::none);
  const fs::path out = in.string() + "_out";
  fs::remove_all(out);
  Summary summary;
  EXPECT_NO_THROW(summary = runCertifyingMap(in.string(), out.string()));
  fs::permissions(in / "locked", fs::perms::owner_all);
  EXPECT_EQ(summary.results.size(), 4u);
  fs::remove_all(in), fs::remove_all(out);
}

TEST(CertifyingMapReview, APointThatLocalizedTheMapIsNotACheckPoint) {
  Map map = surveyed(kOffsets);
  map.history.localizedFrom.push_back({"other name", map.landmarks[0].surveyed, true});
  const auto v = verify(map, map.landmarks, {});
  EXPECT_EQ(v.check.points, 3u);
  EXPECT_TRUE(says(v, "shaped"));
}

TEST(CertifyingMapReview, AnAreaPassesOnlyOnTwentyHeights) {
  std::vector<V> offsets(25, V(0.01, 0.01, 0.01));
  Map map = surveyed(offsets);
  for (std::size_t i = 1; i < map.landmarks.size(); ++i) map.landmarks[i].hasHeight = false;
  Criteria criteria;
  criteria.targetV = 0.05;
  criteria.area = {{436499, 3352199}, {436550, 3352199}, {436550, 3352203}, {436499, 3352203}};
  EXPECT_EQ(verify(map, map.landmarks, criteria).verdict, Verdict::NotVerified);
}

TEST(CertifyingMap, JudgesAMapWithinItsApprovedAreaOnly) {
  std::string report;
  const auto summary =
      runWith("approved-area.csv", "x,y\n436499,3352199\n436503,3352199\n436503,3352203\n436499,3352203\n", &report);
  EXPECT_EQ(summary.results.at(0).verification.check.points, 2u);
  EXPECT_NE(report.find("Only the area within the outline"), std::string::npos);
  EXPECT_NE(report.find("of the ground the scan reached"), std::string::npos);
  EXPECT_NE(report.find("survey-report.html covers the whole map"), std::string::npos);
}

TEST(CertifyingMapReview, SaysWhichMapsWereNotChecked) {
  const auto in = threeSubmittals();
  write(in / "control-points.csv", contents(in / "alpha" / "control-points.csv"));
  fs::remove_all(in / "broken"), fs::remove_all(in / "alpha");
  saveMap(surveyed(kOffsets), (in / "gamma").string());
  const fs::path out = in.string() + "_out";
  fs::remove_all(out);
  const auto summary = runCertifyingMap(in.string(), out.string());
  ASSERT_EQ(summary.results.size(), 1u);
  EXPECT_TRUE(mentions(summary.results[0], "beta"));
  fs::remove_all(in), fs::remove_all(out);
}

TEST(CertifyingMapReview, DoesNotCreditWhatBelongsToAnotherMap) {
  const auto in = threeSubmittals();
  saveMap(surveyed(kOffsets), (in / "alpha" / "older").string());
  write(in / "alpha" / "older" / "cloud.las", "x");
  const auto items = completeness((in / "alpha").string(), (in / "alpha" / "map").string());
  EXPECT_EQ(
      std::count_if(items.begin(), items.end(), [](const Item& i) { return i.name == "Point cloud (LAS)" && !i.found.empty(); }),
      0);
  fs::remove_all(in);
}

TEST(CertifyingMapReview, SaysThatAMapWasChangedOutsideTheProgram) {
  const auto summary = runWith("map/origin.csv", "x,y,z,epsg,units\n436500.0000,3352200.0000,0.0010,0,system\n");
  EXPECT_TRUE(mentions(summary.results[0], "origin.csv"));
}

TEST(CertifyingMapReview, WritesLinesInTheMapsUnit) {
  const auto path = (std::filesystem::temp_directory_path() / "certifying_map_feet.ply").string();
  writeLines({{V(0, 0, 0), V(1200.0 / 3937, 0, 0), SegmentKind::Ground}}, V(0, 0, 0), 0, path, Units::UsSurveyFeet);
  EXPECT_NE(contents(path).find("1.0000 0.0000 0.0000"), std::string::npos) << contents(path);
  EXPECT_NE(contents(path).find("US survey"), std::string::npos) << contents(path);
  std::filesystem::remove(path);
}

TEST(CertifyingMapReview, LinksToAReportWhateverTheFolderIsCalled) {
  Summary summary;
  summary.results.resize(1);
  summary.results[0].name = "Lot #4 \"B\" 50%";
  summary.results[0].error = "no map";
  const auto html = summaryHtml(summary);
  EXPECT_NE(html.find("href=\"Lot%20%234%20%22B%22%2050%25/board-report.html\""), std::string::npos) << html;
}
