#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>

#include "../src/platform.hpp"
#include "cloud.hpp"
#include "las_file.hpp"
#include "submittal.hpp"

using namespace lio_sam_offline;
using las_file::P;
using V = Eigen::Vector3d;

namespace {

namespace fs = std::filesystem;

double ground(double x, double y) { return 10 + 0.01 * (x - 1000) + 0.005 * (y - 2000); }

// Open, gently sloping ground, 40 m square from (1000, 2000).
std::vector<P> field(std::uint8_t cls = 2) {
  std::vector<P> out;
  for (double x = 1000; x <= 1040; x += 0.25)
    for (double y = 2000; y <= 2040; y += 0.25) out.push_back({x, y, ground(x, y), cls});
  return out;
}

// Check points on a 5 by 5 grid of the field, surveyed `below` meters under the cloud: so the cloud is that much too high.
std::vector<Landmark> grid(double below = 0) {
  std::vector<Landmark> out;
  for (int i = 0; i < 25; ++i) {
    const double x = 1005 + 7 * (i % 5), y = 2005 + 7 * (i / 5);
    Landmark l;
    l.name = "CK" + std::to_string(i + 1), l.check = true;
    l.surveyed = V(x, y, ground(x, y) - below);
    out.push_back(l);
  }
  return out;
}

struct Folder {
  fs::path path;
  Folder() {
    static int n = 0;
    path = fs::temp_directory_path() / ("cloud_" + std::to_string(platform::processId()) + "_" + std::to_string(n++));
    fs::create_directories(path);
  }
  ~Folder() { fs::remove_all(path); }
  std::string write(const std::string& name, const std::string& text) const {
    fs::create_directories((path / name).parent_path());
    std::ofstream(path / name, std::ios::binary) << text;
    return (path / name).string();
  }
};

Verification judged(const std::vector<P>& points, const std::vector<Landmark>& surveyed, Criteria criteria = {0.05, 0.05, 0, 0},
                    bool corners = false) {
  Folder f;
  CloudOptions options;
  options.allCorners = corners;
  const auto m = measureCloud({f.write("a.las", las_file::las(points))}, surveyed, options);
  auto v = verify(m.map, m.points, criteria);
  judgeCloud(m, criteria, v);
  return v;
}

std::string csv(const std::vector<Landmark>& points, double unit = 1) {
  std::ostringstream out;
  out.precision(12);
  out << "name,x,y,z,use\n";
  for (const auto& l : points)
    out << l.name << "," << l.surveyed->x() / unit << "," << l.surveyed->y() / unit << "," << l.surveyed->z() / unit << ","
        << (l.check ? "check" : "control") << "\n";
  return out.str();
}

std::string contents(const fs::path& p) {
  std::ifstream in(p);
  return std::string(std::istreambuf_iterator<char>(in), {});
}

}  // namespace

TEST(CertifyingCloud, OpenGroundTestsTheHeightOnly) {
  const auto v = judged(field(), grid(0.03));
  EXPECT_EQ(v.check.heights, 25u);
  EXPECT_EQ(v.check.horizontals, 0u);
  EXPECT_NEAR(v.check.height, 0.03, 0.002);
  EXPECT_TRUE(v.heightOnly);
  EXPECT_EQ(v.verdict, Verdict::Meets);
  EXPECT_FALSE(v.classH);
  EXPECT_TRUE(v.classV);
  EXPECT_TRUE(v.points.at(0).automatic && !v.points.at(0).hasFlat);
  EXPECT_EQ(v.points.at(0).note, "ground height only");
}

TEST(CertifyingCloud, CannotPassAHorizontalTargetAlone) {
  EXPECT_EQ(judged(field(), grid(), {0.05, 0, 0, 0}).verdict, Verdict::NotVerified);
}

TEST(CertifyingCloud, ACloudThatIsMetersHighMisses) {
  const auto v = judged(field(), grid(2.5));
  EXPECT_EQ(v.verdict, Verdict::Misses);
  EXPECT_NEAR(v.check.height, 2.5, 0.002);
}

TEST(CertifyingCloud, APointOutsideTheCloudLeavesItNotVerified) {
  auto points = grid();
  points[3].surveyed = V(3000, 3000, 10);
  const auto v = judged(field(), points);
  EXPECT_EQ(v.unmeasured, 1u);
  EXPECT_EQ(v.verdict, Verdict::NotVerified);
  EXPECT_FALSE(v.points.at(3).offset);
}

TEST(CertifyingCloud, MeasuresTheGroundNotWhatIsAboveIt) {
  for (const std::uint8_t cls : {std::uint8_t(2), std::uint8_t(1)}) {  // sorted into classes, and not
    auto cloud = field(cls);
    // A roof over part of the ground at CK1 (1005, 2005), and a wall beside it.
    for (double x = 1004.5; x <= 1005.3; x += 0.1)
      for (double y = 2004.5; y <= 2006; y += 0.1) cloud.push_back({x, y, 13, std::uint8_t(cls == 2 ? 6 : 1)});
    for (double y = 2004; y <= 2006; y += 0.05)
      for (double z = 0; z <= 3; z += 0.1) cloud.push_back({1005.4, y, ground(1005.4, y) + z, std::uint8_t(cls == 2 ? 6 : 1)});
    const auto v = judged(cloud, grid());
    ASSERT_TRUE(v.points.at(0).offset) << int(cls);
    EXPECT_NEAR(v.points.at(0).offset->z(), 0, 0.01) << int(cls);
  }
}

// Scanner noise must not pull the ground down, as taking the lowest points would.
TEST(CertifyingCloud, NoiseDoesNotBiasTheHeight) {
  for (const std::uint8_t cls : {std::uint8_t(2), std::uint8_t(1)}) {
    std::mt19937 random(5);
    std::normal_distribution<double> noise(0, 0.02);
    std::vector<P> cloud;
    for (double x = 1000; x <= 1040; x += 0.08)
      for (double y = 2000; y <= 2040; y += 0.08) cloud.push_back({x, y, ground(x, y) + noise(random), cls});
    const auto v = judged(cloud, grid());
    EXPECT_NEAR(v.check.mean.z(), 0, 0.004) << int(cls);
    EXPECT_LT(v.check.height, 0.008) << int(cls);
  }
}

TEST(CertifyingCloud, CornersAndPolesGiveTheHorizontalError) {
  auto cloud = field();
  for (double z = 0.05; z < 3; z += 0.1) {
    for (double s = 0; s < 5; s += 0.03) {
      cloud.push_back({1010 - s, 2010, ground(1010 - s, 2010) + z, 6});
      cloud.push_back({1010, 2010 + s, ground(1010, 2010 + s) + z, 6});
    }
    for (int i = 0; i < 24; ++i)
      cloud.push_back({1025 + 0.1 * std::cos(i * M_PI / 12), 2025 + 0.1 * std::sin(i * M_PI / 12), ground(1025, 2025) + z, 1});
  }
  std::vector<Landmark> surveyed(2);
  surveyed[0].name = "corner", surveyed[0].surveyed = V(1010.05, 2010, ground(1010, 2010));
  surveyed[1].name = "pole", surveyed[1].surveyed = V(1025.05, 2025, ground(1025, 2025));
  surveyed[0].check = surveyed[1].check = true;
  const auto v = judged(cloud, surveyed, {0.05, 0.05, 0, 0}, true);
  ASSERT_EQ(v.check.horizontals, 2u);
  for (const auto& p : v.points) {
    EXPECT_TRUE(p.hasFlat) << p.name;
    EXPECT_NEAR(p.offset->x(), -0.05, 0.02) << p.name;
    EXPECT_NEAR(p.offset->y(), 0, 0.02) << p.name;
    EXPECT_EQ(p.note, "corner or pole, and ground height") << p.name;
  }
}

TEST(CertifyingCloud, AControlPointIsNotACheckPointUnderAnotherName) {
  auto points = grid();
  Landmark control = points[0];
  control.name = "CP1", control.check = false, control.used = true;
  points.push_back(control);
  const auto v = judged(field(), points);
  EXPECT_EQ(v.check.points, 24u);
}

TEST(CertifyingCloud, ChecksASubmittalOfTilesInFeet) {
  constexpr double foot = 1200.0 / 3937;
  const std::string wkt =
      "PROJCS[\"feet\",GEOGCS[\"g\",DATUM[\"d\",SPHEROID[\"s\",6378137,298.257]],PRIMEM[\"Greenwich\",0],"
      "UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],PARAMETER[\"central_meridian\",-81],"
      "UNIT[\"US survey foot\",0.304800609601219]]";
  // The same field in numbers of feet, in two tiles in a folder of their own, beside a folder of imagery.
  std::vector<P> west, east;
  for (const auto& p : field()) (p.x < 1020 ? west : east).push_back(p);
  std::vector<Landmark> surveyed = grid(0.1);  // 0.1 ft too high
  for (auto& l : surveyed) *l.surveyed *= foot;
  Folder in, out;
  in.write("lidar/west.las", las_file::las(west, wkt));
  in.write("lidar/east.las", las_file::las(east, wkt));
  in.write("control.csv", csv(surveyed, foot));
  in.write("imagery/a.jpg", "x");
  in.write("certifying-map.yaml", "height_unit: us_survey_foot\n");
  ASSERT_EQ(submittalsIn(in.path.string()).size(), 1u);
  const auto summary = runCertifyingMap(in.path.string(), (out.path / "r").string());
  const Result& r = summary.results.at(0);
  ASSERT_FALSE(r.failed()) << r.error;
  EXPECT_TRUE(r.fromCloud);
  EXPECT_EQ(r.verification.check.heights, 25u);
  EXPECT_NEAR(r.verification.check.height, 0.1 * foot, 0.001);
  const auto name = in.path.filename();
  const std::string report = contents(out.path / "r" / name / "board-report.html");
  EXPECT_NE(report.find("Independence of the check points is declared by the submitter, not verified"), std::string::npos);
  EXPECT_NE(report.find("height only"), std::string::npos);
  EXPECT_EQ(report.find("Horizontal Positional Accuracy Class"), std::string::npos);
  EXPECT_NE(contents(out.path / "r" / "summary.csv").find("(height only)"), std::string::npos);
  EXPECT_NE(contents(out.path / "r" / "summary.csv").find(",US survey feet,,0.100"), std::string::npos)
      << contents(out.path / "r" / "summary.csv");
}

TEST(CertifyingCloud, SaysWhyACloudCannotBeUsed) {
  Folder in, out;
  in.write("cloud.laz", "not a cloud");
  in.write("control.csv", csv(grid()));
  const auto summary = runCertifyingMap(in.path.string(), (out.path / "r").string());
  EXPECT_NE(summary.results.at(0).error.find("cloud.laz"), std::string::npos) << summary.results.at(0).error;
}

// The whole check, of a submittal with these files. `yaml`: its certifying-map.yaml, beside 5 cm targets.
namespace {

struct Run {
  Result result;
  std::string report, csv, html;
};

Run run(const std::vector<std::pair<std::string, std::string>>& files, const std::string& yaml = "") {
  Folder in, out;
  in.write("certifying-map.yaml", "target_horizontal_cm: 5\ntarget_vertical_cm: 5\n" + yaml);
  for (const auto& [name, text] : files) in.write(name, text);
  const auto summary = runCertifyingMap(in.path.string(), (out.path / "r").string());
  EXPECT_EQ(summary.results.size(), 1u);
  return {summary.results.at(0), contents(out.path / "r" / in.path.filename() / "board-report.html"),
          contents(out.path / "r" / "summary.csv"), contents(out.path / "r" / "summary.html")};
}

// 22 thin poles on open ground, and their surveyed places, `shift` meters in x from where the cloud has the first `shifted`.
std::vector<Landmark> poles(std::vector<P>& cloud, int shifted = 0, double shift = 0.8) {
  std::vector<Landmark> out;
  for (int i = 0; i < 22; ++i) {
    const double x = 1004 + 6.5 * (i % 6), y = 2004 + 9 * (i / 6);
    for (double z = 0.05; z < 3; z += 0.1)
      for (int k = 0; k < 24; ++k)
        cloud.push_back({x + 0.1 * std::cos(k * M_PI / 12), y + 0.1 * std::sin(k * M_PI / 12), ground(x, y) + z, 1});
    Landmark l;
    l.name = "P" + std::to_string(i + 1), l.check = true;
    l.surveyed = V(x + (i < shifted ? shift : 0), y, ground(x + (i < shifted ? shift : 0), y));
    out.push_back(l);
  }
  return out;
}

const std::string kFeet =
    "PROJCS[\"feet\",GEOGCS[\"g\",DATUM[\"d\",SPHEROID[\"s\",6378137,298.257]],PRIMEM[\"Greenwich\",0],"
    "UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],PARAMETER[\"central_meridian\",-81],"
    "UNIT[\"US survey foot\",0.304800609601219]]";

}  // namespace

TEST(CertifyingCloudReview, ControlWinsWhateverTheFilesAreCalled) {
  auto check = grid(), control = grid();
  for (auto& l : control) l.check = false;
  for (const char* name : {"check.csv", "points-check.csv"}) {
    const auto r = run({{"a.las", las_file::las(field())}, {name, csv(check)}, {"control.csv", csv(control)}});
    EXPECT_EQ(r.result.verification.check.points, 0u) << name;
    EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified) << name;
    EXPECT_NE(r.report.find("control and as check"), std::string::npos) << name;
  }
}

TEST(CertifyingCloudReview, AControlFileThatCannotBeReadStopsAPass) {
  const auto r = run({{"a.las", las_file::las(field())}, {"check.csv", csv(grid())}, {"control.csv", "name,x,y,z\nCP1,a,b,c\n"}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
}

TEST(CertifyingCloudReview, ListedCornersThatAreNotThereStopAPass) {
  auto cloud = field();
  const auto good = poles(cloud);
  auto r = run({{"a.las", las_file::las(cloud)}, {"check.csv", csv(good)}}, "corners_and_poles: all\n");
  EXPECT_EQ(r.result.verification.verdict, Verdict::Meets);
  EXPECT_FALSE(r.result.verification.heightOnly);
  EXPECT_NE(r.report.find("ONLY 22 checkpoints"), std::string::npos) << r.report;

  cloud = field();
  const auto bad = poles(cloud, 8);
  r = run({{"a.las", las_file::las(cloud)}, {"check.csv", csv(bad)}}, "corners_and_poles: all\n");
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_FALSE(r.result.verification.classH);
  EXPECT_NE(r.report.find("within 0.5 m"), std::string::npos);
}

TEST(CertifyingCloudReview, ObjectsThatAreNotListedGiveNoHorizontalError) {
  auto cloud = field();
  auto points = poles(cloud, 22, 0.3);
  const auto r = run({{"a.las", las_file::las(cloud)}, {"check.csv", csv(points)}});
  EXPECT_EQ(r.result.verification.check.horizontals, 0u);
  EXPECT_TRUE(r.result.verification.heightOnly);
}

TEST(CertifyingCloudReview, AnUnstatedHeightUnitStopsAPass) {
  constexpr double foot = 1200.0 / 3937;
  auto points = grid();
  for (auto& l : points) *l.surveyed *= foot;
  const std::vector<std::pair<std::string, std::string>> files = {{"a.las", las_file::las(field(), kFeet)},
                                                                  {"check.csv", csv(points, foot)}};
  auto r = run(files);
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_NE(r.report.find("does not state the unit of its heights"), std::string::npos);
  r = run(files, "height_unit: us_survey_foot\n");
  EXPECT_EQ(r.result.verification.verdict, Verdict::Meets);
  EXPECT_NE(r.report.find("US survey feet"), std::string::npos);
  // Meters after all: the heights were not what their numbers were taken for.
  auto metric = grid();
  for (auto& l : metric) l.surveyed->x() *= foot, l.surveyed->y() *= foot;
  r = run({{"a.las", las_file::las(field(), kFeet)},
           {"check.csv", "name,x,y,z,use\n" +
                             [&] {
                               std::string out;
                               for (const auto& l : metric)
                                 out += l.name + "," + std::to_string(l.surveyed->x() / foot) + "," +
                                        std::to_string(l.surveyed->y() / foot) + "," + std::to_string(l.surveyed->z()) +
                                        ",check\n";
                               return out;
                             }()}},
          "height_unit: m\n");
  EXPECT_EQ(r.result.verification.verdict, Verdict::Meets);
}

TEST(CertifyingCloudReview, FilesThatDisagreeAreNotAveragedIntoAPass) {
  auto high = field(), low = field();
  for (auto& p : high) p.z += 0.1;
  for (auto& p : low) p.z -= 0.1;
  const auto r = run({{"v1.las", las_file::las(high)}, {"v2.las", las_file::las(low)}, {"check.csv", csv(grid())}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_NE(r.report.find("files disagree"), std::string::npos);
}

TEST(CertifyingCloudReview, SaysADisagreementInFeet) {
  auto high = field(), low = field();
  for (auto& p : high) p.z += 0.1;
  for (auto& p : low) p.z -= 0.1;
  auto surveyed = grid();
  for (auto& l : surveyed) *l.surveyed *= 1200.0 / 3937;
  const auto r = run({{"v1.las", las_file::las(high, kFeet)},
                      {"v2.las", las_file::las(low, kFeet)},
                      {"check.csv", csv(surveyed, 1200.0 / 3937)}},
                     "height_unit: us_survey_foot\n");
  EXPECT_NE(r.report.find("by more than 0.16 US ft"), std::string::npos) << r.report;
  EXPECT_NE(r.report.find("0.20 US ft)"), std::string::npos) << r.report;
}

TEST(CertifyingCloudReview, NeitherTreesNorRoofsAreTheGround) {
  // Classified: no ground return within 1 m of the point, and leaves that are not classified lower down than a roof.
  auto cloud = field();
  const auto at = [](const P& p) { return std::hypot(p.x - 1005, p.y - 2005); };
  cloud.erase(std::remove_if(cloud.begin(), cloud.end(), [&](const P& p) { return at(p) < 1.2; }), cloud.end());
  for (double x = 1004.2; x < 1005.8; x += 0.1)
    for (double y = 2004.2; y < 2005.8; y += 0.1) cloud.push_back({x, y, ground(x, y) + 2.7, 1});
  auto v = judged(cloud, grid());
  ASSERT_TRUE(v.points.at(0).hasHeight);
  EXPECT_NEAR(v.points.at(0).offset->z(), 0, 0.02);
  // Not classified, under a wide roof 8 m up with nothing below it: not measured.
  cloud = field(1);
  cloud.erase(std::remove_if(cloud.begin(), cloud.end(), [&](const P& p) { return at(p) < 3; }), cloud.end());
  for (double x = 1002; x < 1008; x += 0.2)
    for (double y = 2002; y < 2008; y += 0.2)
      if (std::hypot(x - 1005, y - 2005) < 3) cloud.push_back({x, y, ground(x, y) + 8, 1});
  v = judged(cloud, grid());
  EXPECT_FALSE(v.points.at(0).hasHeight) << v.points.at(0).offset->z();
  EXPECT_EQ(v.verdict, Verdict::NotVerified);
}

TEST(CertifyingCloudReview, TooFewOrCrowdedCheckPointsDoNotPass) {
  auto few = grid();
  few.resize(19);
  EXPECT_EQ(run({{"a.las", las_file::las(field())}, {"check.csv", csv(few)}}).result.verification.verdict, Verdict::NotVerified);
  std::vector<Landmark> crowd = grid();
  for (int i = 0; i < 25; ++i) {
    const double x = 1005 + 0.07 * (i % 5), y = 2005 + 0.07 * (i / 5);
    crowd[std::size_t(i)].surveyed = V(x, y, ground(x, y));
  }
  auto r = run({{"a.las", las_file::las(field())}, {"check.csv", csv(crowd)}});
  EXPECT_EQ(r.result.verification.check.points, 1u);
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  // Far enough apart, but all in one corner of the site.
  for (int i = 0; i < 25; ++i) {
    const double x = 1002 + 1.5 * (i % 5), y = 2002 + 1.5 * (i / 5);
    crowd[std::size_t(i)].surveyed = V(x, y, ground(x, y));
  }
  r = run({{"a.las", las_file::las(field())}, {"check.csv", csv(crowd)}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_NE(r.report.find("one part of the site"), std::string::npos);
}

TEST(CertifyingCloudReview, TheSummarySaysThatIndependenceIsOnlyDeclared) {
  const auto r = run({{"a.las", las_file::las(field())}, {"check.csv", csv(grid())}});
  EXPECT_NE(r.csv.find("independence declared"), std::string::npos) << r.csv;
  EXPECT_NE(r.html.find("independence declared"), std::string::npos);
  EXPECT_EQ(r.report.find("independent check points</h2>"), std::string::npos);
}

TEST(CertifyingCloudReview, CloudAndControlInFoldersOfTheirOwnAreOneSubmittal) {
  const auto r = run({{"lidar/c.las", las_file::las(field())}, {"survey/control.csv", csv(grid())}});
  EXPECT_FALSE(r.result.failed()) << r.result.error;
  EXPECT_EQ(r.result.verification.check.points, 25u);
}

TEST(CertifyingCloudReview, SaysWhatWasNotLookedAt) {
  const auto r = run({{"a.las", las_file::las(field())}, {"check.csv", csv(grid())}, {".old/b.las", "x"}});
  EXPECT_NE(r.report.find(".old"), std::string::npos);
}

// Check points on one spot count once, by the worst of them, whichever is listed first.
TEST(CertifyingCloudReview, ACrowdIsJudgedByTheWorstOfIt) {
  for (const bool badFirst : {false, true}) {
    auto points = grid();
    Landmark bad = points[0];
    bad.name = "BAD";
    bad.surveyed = V(1005.5, 2005, ground(1005.5, 2005) - 0.35);
    points.insert(badFirst ? points.begin() : points.end(), bad);
    const auto v = judged(field(), points);
    EXPECT_EQ(v.check.points, 25u) << badFirst;
    EXPECT_EQ(v.verdict, Verdict::Misses) << badFirst;
    EXPECT_NEAR(v.check.height, 0.35 / 5, 0.003) << badFirst;
  }
}

// A point of the crowd that cannot be measured is the worst there is.
TEST(CertifyingCloudReview, ACrowdWithAnUnmeasuredPointDoesNotPass) {
  auto cloud = field();
  cloud.erase(std::remove_if(cloud.begin(), cloud.end(), [](const P& p) { return std::hypot(p.x - 1005, p.y - 2005) < 4; }),
              cloud.end());
  auto points = grid();
  for (auto& l : points)
    if (l.name == "CK1") l.surveyed = V(1009.35, 2005, ground(1009.35, 2005));  // at the edge of a hole in the cloud
  Landmark inside = points[0];
  inside.name = "IN", inside.surveyed = V(1008.4, 2005, ground(1008.4, 2005));  // and 0.95 m into it
  points.push_back(inside);
  Folder f;
  const auto m = measureCloud({f.write("a.las", las_file::las(cloud))}, points);
  auto v = verify(m.map, m.points, {0.05, 0.05, 0, 0});
  EXPECT_EQ(v.unmeasured, 1u);
  EXPECT_EQ(v.verdict, Verdict::NotVerified);
}

// The position may be worst at one of them and the height at another: both count.
TEST(CertifyingCloudReview, ACrowdKeepsTheWorstPositionAndTheWorstHeight) {
  auto cloud = field();
  const auto all = poles(cloud, 1, 0.3);
  Landmark low = all[0];
  low.name = "LOW";
  low.surveyed = V(all[0].surveyed->x(), all[0].surveyed->y() + 0.7, ground(1004, 2004.7) - 0.35);
  CloudOptions options;
  options.corners = {all[0].name};
  Folder f;
  const auto m = measureCloud({f.write("a.las", las_file::las(cloud))}, {all[0], low}, options);
  const auto v = verify(m.map, m.points, {0.05, 0.05, 0, 0});
  ASSERT_EQ(v.points.size(), 1u);
  ASSERT_TRUE(v.points[0].offset);
  EXPECT_NEAR(v.points[0].offset->head<2>().norm(), 0.3, 0.02);
  EXPECT_NEAR(v.points[0].offset->z(), 0.35, 0.02);
}
