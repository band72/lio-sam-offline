#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>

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

// Check points on a 5 by 5 grid of the field, surveyed `below` metres under the cloud: so the cloud is that much too high.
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
    path = fs::temp_directory_path() / ("cloud_" + std::to_string(getpid()) + "_" + std::to_string(n++));
    fs::create_directories(path);
  }
  ~Folder() { fs::remove_all(path); }
  std::string write(const std::string& name, const std::string& text) const {
    fs::create_directories((path / name).parent_path());
    std::ofstream(path / name, std::ios::binary) << text;
    return (path / name).string();
  }
};

Verification judged(const std::vector<P>& points, const std::vector<Landmark>& surveyed, Criteria criteria = {0.05, 0.05, 0, 0}) {
  Folder f;
  const auto m = measureCloud({f.write("a.las", las_file::las(points))}, surveyed);
  return verify(m.map, surveyed, criteria);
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

TEST(CertifyingCloud, ACloudThatIsMetresHighMisses) {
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
  const auto v = judged(cloud, surveyed);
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
}

TEST(CertifyingCloud, SaysWhyACloudCannotBeUsed) {
  Folder in, out;
  in.write("cloud.laz", "not a cloud");
  in.write("control.csv", csv(grid()));
  const auto summary = runCertifyingMap(in.path.string(), (out.path / "r").string());
  EXPECT_NE(summary.results.at(0).error.find("cloud.laz"), std::string::npos) << summary.results.at(0).error;
}
