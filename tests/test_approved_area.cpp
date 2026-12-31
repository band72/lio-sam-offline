#include <gtest/gtest.h>
#include "../src/platform.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "las_file.hpp"
#include "submittal.hpp"

using namespace lio_sam_offline;
using las_file::P;

namespace {

namespace fs = std::filesystem;

double ground(double x, double y) { return 10 + 0.01 * (x - 1000) + 0.005 * (y - 2000); }

// Open ground, 80 m square from (1000, 2000), 30 cm too high east of x = 1040.
std::string cloud() {
  std::vector<P> out;
  for (double x = 1000; x <= 1080; x += 0.25)
    for (double y = 2000; y <= 2080; y += 0.25) out.push_back({x, y, ground(x, y) + (x > 1040 ? 0.3 : 0), 2});
  return las_file::las(out);
}

// Check points every 7 m: 25 in the south-west, the good part, and 25 in the south-east.
std::string points(int west = 25) {
  std::ostringstream out;
  out.precision(12);
  out << "name,x,y,z,use\n";
  for (int i = 0; i < west; ++i) {
    const double x = 1005 + 7 * (i % 5), y = 2005 + 7 * (i / 5);
    out << "W" << i + 1 << "," << x << "," << y << "," << ground(x, y) << ",check\n";
  }
  for (int i = 0; i < 25; ++i) {
    const double x = 1045 + 7 * (i % 5), y = 2005 + 7 * (i / 5);
    out << "E" << i + 1 << "," << x << "," << y << "," << ground(x, y) << ",check\n";
  }
  return out.str();
}

const char* const kWest = "x,y\n1000,2000\n1038,2000\n1038,2040\n1000,2040\n";

struct Run {
  Result result;
  std::string report, csv;
};

Run run(const std::vector<std::pair<std::string, std::string>>& files, const std::string& after = "") {
  static int n = 0;
  const fs::path dir = fs::temp_directory_path() / ("area_" + std::to_string(platform::processId()) + "_" + std::to_string(n++));
  const fs::path in = dir / "in", out = dir / "out";
  fs::create_directories(in);
  std::ofstream(in / "certifying-map.yaml") << "target_vertical_cm: 5\n";
  for (const auto& [name, text] : files) {
    fs::create_directories((in / name).parent_path());
    std::ofstream(in / name, std::ios::binary) << text;
  }
  const auto contents = [](const fs::path& p) {
    std::ifstream file(p);
    return std::string(std::istreambuf_iterator<char>(file), {});
  };
  const auto summary = runCertifyingMap(in.string() + after, out.string());
  Run r{summary.results.at(0), contents(out / "in" / "board-report.html"), contents(out / "summary.csv")};
  fs::remove_all(dir);
  return r;
}

bool has(const std::string& text, const char* part) { return text.find(part) != std::string::npos; }

}  // namespace

TEST(ApprovedArea, OnlyTheCheckPointsInsideAreJudged) {
  const auto whole = run({{"a.las", cloud()}, {"check.csv", points()}});
  EXPECT_EQ(whole.result.verification.verdict, Verdict::Misses);
  EXPECT_FALSE(has(whole.report, "within the outline"));

  const auto part = run({{"a.las", cloud()}, {"check.csv", points()}, {"approved-area.csv", kWest}});
  EXPECT_EQ(part.result.verification.verdict, Verdict::Meets) << part.report;
  EXPECT_EQ(part.result.verification.check.heights, 25u);
  EXPECT_TRUE(has(part.report, "Certified only within the outline"));
  EXPECT_TRUE(has(part.report, "outside the approved area: not counted"));
  EXPECT_TRUE(has(part.report, "30.0 cm"));  // the errors outside are still shown
  EXPECT_TRUE(has(part.report, "<svg") && has(part.report, "stroke-dasharray"));
  EXPECT_TRUE(has(part.report, "1520")) << "the outline's size";
  EXPECT_TRUE(has(part.csv, "within the approved area only")) << part.csv;
  EXPECT_TRUE(part.result.problems.empty() || !has(part.result.problems.back(), "could not be read"));
}

TEST(ApprovedArea, ANotCertifiedResultDoesNotSayCertified) {
  const auto r = run({{"a.las", cloud()}, {"check.csv", points(19)}, {"approved-area.csv", kWest}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_FALSE(has(r.report, "Certified only within"));
  EXPECT_TRUE(has(r.report, "inside the approved area"));
}

TEST(ApprovedArea, CheckPointsInACornerOfTheOutlineDoNotPass) {
  // The outline is the whole 80 m square, and the check points the south-west 28 m.
  const auto r = run({{"a.las", cloud()},
                      {"check.csv", points().substr(0, points().find("E1,"))},
                      {"approved-area.csv", "x,y\n1000,2000\n1100,2000\n1100,2100\n1000,2100\n"}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_TRUE(has(r.report, "one part of the approved area")) << r.report;
}

TEST(ApprovedArea, AnOutlineThatCannotBeUsedStopsAPass) {
  const std::string good = points().substr(0, points().find("E1,"));
  for (const char* bad : {"x,y\n1000,2000\n1038,2000\n", "x,y\n1000,2000\n1038,2040\n1038,2000\n1000,2040\n",
                          "x,y\n1000,2000\nabc,2000\n1038,2040\n"}) {
    const auto r = run({{"a.las", cloud()}, {"check.csv", good}, {"approved-area.csv", bad}});
    EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified) << bad;
    EXPECT_TRUE(has(r.report, "approved-area.csv")) << bad;
  }
}

TEST(ApprovedArea, AnOutlineElsewhereIsSaidNotToBeUsed) {
  const auto r = run({{"a.las", cloud()}, {"check.csv", points()}, {"drawings/approved-area.csv", kWest}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::Misses);
  EXPECT_TRUE(has(r.report, ((fs::path("drawings") / "approved-area.csv").string() + " was not used").c_str()));
}

TEST(ApprovedAreaReview, AnOutlineFarLargerThanTheScanDoesNotPass) {
  const std::string good = points().substr(0, points().find("E1,"));
  const auto r =
      run({{"a.las", cloud()}, {"check.csv", good}, {"approved-area.csv", "x,y\n1000,2000\n4000,2000\n4000,2040\n1000,2040\n"}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
  EXPECT_TRUE(has(r.report, "the scan reaches")) << r.report;
}

TEST(ApprovedAreaReview, TheFileIsFoundWhateverItsLettersAre) {
  const auto r = run({{"a.las", cloud()}, {"check.csv", points()}, {"Approved-Area.CSV", kWest}});
  EXPECT_EQ(r.result.verification.check.heights, 25u);
#ifndef _WIN32  // where both names are the same file
  const std::string west = points().substr(0, points().find("E1,"));
  const auto two = run({{"a.las", cloud()}, {"check.csv", west}, {"Approved-Area.csv", kWest}, {"approved-area.csv", kWest}});
  EXPECT_EQ(two.result.verification.verdict, Verdict::NotVerified);
#endif
}

TEST(ApprovedAreaReview, ASlashAfterTheFolderDoesNotContradict) {
  const auto r = run({{"a.las", cloud()}, {"check.csv", points()}, {"approved-area.csv", kWest}}, "/");
  EXPECT_FALSE(has(r.report, "was not used"));
  EXPECT_TRUE(has(r.report, "Certified only within"));
}

TEST(ApprovedAreaReview, PointsLeftOutAreSaidAtTheTop) {
  const auto r = run({{"a.las", cloud()}, {"check.csv", points()}, {"approved-area.csv", kWest}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::Meets);
  EXPECT_TRUE(has(r.report, "25 check points outside it were not counted")) << r.report;
  EXPECT_TRUE(has(r.csv, "25 points outside not counted")) << r.csv;
}

// A narrow slit of the outline that reaches in only to drop a bad point.
TEST(ApprovedAreaReview, CuttingAroundABadPointDoesNotPass) {
  std::string csv = points().substr(0, points().find("E1,"));
  csv += "BAD,1015.5,2019," + std::to_string(ground(1015.5, 2019) - 0.35) + ",check\n";
  const char* slit = "x,y\n1000,2000\n1038,2000\n1038,2040\n1000,2040\n1000,2019.4\n1019.4,2019.4\n1019.4,2018.6\n1000,2018.6\n";
  const auto r = run({{"a.las", cloud()}, {"check.csv", csv}, {"approved-area.csv", slit}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified) << r.report;
  EXPECT_TRUE(has(r.report, "cut around"));
}

TEST(ApprovedAreaReview, TwentyOfThemNeedAHeight) {
  std::string csv = "name,x,y,z,use\n";
  for (int i = 0; i < 25; ++i) {
    const double x = 1005 + 7 * (i % 5), y = 2005 + 7 * (i / 5);
    csv += "P" + std::to_string(i) + "," + std::to_string(x) + "," + std::to_string(y) + "," +
           (i == 0 ? std::to_string(ground(x, y)) : "") + ",check\n";
  }
  const auto r = run({{"a.las", cloud()}, {"check.csv", csv}, {"approved-area.csv", kWest}});
  EXPECT_EQ(r.result.verification.verdict, Verdict::NotVerified);
}

// The outline marks the folder it lies in as one submittal, also when all else is in folders of its own.
TEST(ApprovedAreaReview, AFolderWithAnOutlineIsOneSubmittal) {
  const fs::path dir = fs::temp_directory_path() / ("area_own_" + std::to_string(platform::processId()));
  fs::create_directories(dir / "map");
  fs::create_directories(dir / "control");
  std::ofstream(dir / "map" / "GlobalMap.pcd") << "x";
  std::ofstream(dir / "control" / "check.csv") << points();
  std::ofstream(dir / "approved-area.csv") << kWest;
  EXPECT_EQ(submittalsIn(dir.string()), std::vector<std::string>{dir.string()});
  fs::remove_all(dir);
}
