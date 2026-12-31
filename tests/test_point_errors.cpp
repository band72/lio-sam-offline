// Errors at surveyed points along the path, and how the report and the CSV show them.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <random>

#include "../src/platform.hpp"
#include "../src/text_file.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_maker.hpp"
#include "control_lines.hpp"
#include "point_errors.hpp"
#include "track_check.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

namespace {

const Vector3d kPost{0, 3, 4};  // from the scanner: 5 m away
const Vector3d kOrigin{330000, 4690000, 30};

// 100 m north at 2 m/s, then back over the same line. Seen from the scanner, the post is always on its left.
Map outAndBack() {
  std::vector<TrajectoryPoint> path;
  for (int i = 0; i <= 200; ++i) {
    const double along = i <= 100 ? i : 200 - i, yaw = i <= 100 ? M_PI / 2 : -M_PI / 2;
    path.push_back({1000 + 0.5 * i, {0, along, 0}, {0, 0, yaw}, 0});
  }
  Map map = makeMap(path, {kPost}, {{5, 0, 1}});
  map.origin = kOrigin;
  return map;
}
// A surveyed point that the map shows `off` from where it was surveyed, at each of the keyframes.
Landmark seenAt(const Map& map, const std::string& name, const std::vector<std::pair<std::size_t, Vector3d>>& passes,
                const Vector3d& at) {
  Landmark l{name, {}, at + kOrigin};
  for (const auto& [k, off] : passes) l.seen.push_back({k, map.trajectory[k].transform().inverse() * (at + off)});
  return l;
}
bool has(const std::string& in, const std::string& text) { return in.find(text) != std::string::npos; }

struct File {
  std::string path =
      (std::filesystem::temp_directory_path() / ("point-errors-" + std::to_string(platform::processId()) + ".csv")).string();
  ~File() { std::filesystem::remove(path); }
};

}  // namespace

TEST(PointErrors, SayWhenWhereAndWhichWay) {
  Map m = outAndBack();
  // Passed twice, last pass first in the list. Their average is 0, which would hide both errors.
  m.landmarks.push_back(seenAt(m, "A", {{160, {-0.1, -0.2, -0.05}}, {40, {0.1, 0.2, 0.05}}}, {-3, 40, 4}));
  const auto e = pointErrors(m);
  ASSERT_EQ(e.size(), 2u);
  EXPECT_EQ(e[0].keyframe, 40u);
  EXPECT_TRUE(e[0].pass == 1 && e[1].pass == 2 && e[1].passes == 2 && !e[0].check);
  EXPECT_NEAR(e[0].time, 1020, 1e-9);
  EXPECT_NEAR(e[0].sinceStart, 20, 1e-9);
  EXPECT_NEAR(e[0].distance, 40, 1e-9);
  EXPECT_NEAR(e[1].distance, 160, 1e-9);
  EXPECT_NEAR(e[0].range, Vector3d(-2.9, 0.2, 4.05).norm(), 1e-9);
  EXPECT_LT((e[0].error - Vector3d(0.1, 0.2, 0.05)).norm(), 1e-6);
  // North at first: the error is ahead and to the right. South on the way back, with the opposite error: the same again.
  for (const auto& p : e) {
    EXPECT_NEAR(p.ahead, 0.2, 1e-6);
    EXPECT_NEAR(p.left, -0.1, 1e-6);
  }
  EXPECT_FALSE(e[0].before);
}
namespace {
// The six numbers of every LINE on a layer.
std::vector<std::vector<double>> linesOn(const std::string& layer, const std::string& path) {
  std::ifstream in(path);
  std::vector<std::vector<double>> out;
  std::string code, value, kind;
  bool here = false;
  while (std::getline(in, code) && std::getline(in, value)) {
    if (code == "0") kind = value, here = false;
    if (code == "8" && kind == "LINE" && value == layer) here = true, out.emplace_back();
    if (here && (code.size() == 2) && (code[1] == '0' || code[1] == '1') && code[0] <= '3')
      out.back().push_back(std::stod(value));
  }
  return out;
}
}  // namespace
TEST(ControlLines, LeadFromThePathToTheControl) {
  Map m = outAndBack();
  m.landmarks.push_back(seenAt(m, "A", {{40, {0.1, 0.2, 0.05}}, {160, {0, 0, 0}}}, {-3, 40, 4}));
  m.landmarks.push_back(seenAt(m, "flat", {{10, {0.3, 0, 7}}}, {-3, 10, 4}));
  m.landmarks[1].hasHeight = false, m.landmarks[1].check = true;
  m.landmarks.push_back({"loose", {{10, kPost}}, {}});
  m.landmarks.push_back({"not placed", {}, kOrigin});
  File f;
  const ControlLines n = writeControlLines(m, f.path);
  EXPECT_TRUE(n.leads == 4 && n.differences == 3);
  const auto leads = linesOn("LEAD_LINES", f.path), off = linesOn("DIFFERENCES", f.path);
  ASSERT_TRUE(leads.size() == 4 && off.size() == 3);
  const auto same = [](const std::vector<double>& line, const Vector3d& from, const Vector3d& to) {
    ASSERT_EQ(line.size(), 6u);
    EXPECT_LT((Vector3d(line[0], line[1], line[2]) - from - kOrigin).norm(), 2e-4);
    EXPECT_LT((Vector3d(line[3], line[4], line[5]) - to - kOrigin).norm(), 2e-4);
  };
  same(leads[0], {0, 40, 0}, {-2.9, 40.2, 4.05});
  same(off[0], {-2.9, 40.2, 4.05}, {-3, 40, 4});
  same(off[2], {-2.7, 10, 11}, {-3, 10, 11});  // level: the height was not surveyed
  std::ifstream in(f.path);
  const std::string all((std::istreambuf_iterator<char>(in)), {});
  in.close();  // Windows does not replace a file that is open
  EXPECT_TRUE(has(all, "\ndx -0.100 dy -0.200 dz -0.050\n") && has(all, "\ndx -0.300 dy +0.000\n"));
  EXPECT_TRUE(has(all, "\nCHECK\n") && has(all, "\nLANDMARKS\n") && has(all, "\nnot placed\n") && !has(all, "_BEFORE"));

  m.unadjusted = m.trajectory;  // Adjust moved everything 1 m north
  for (auto& p : m.unadjusted) p.position.y() -= 1;
  writeControlLines(m, f.path);
  same(linesOn("LEAD_LINES_BEFORE", f.path).at(0), {0, 39, 0}, {-2.9, 39.2, 4.05});
  same(linesOn("DIFFERENCES_BEFORE", f.path).at(0), {-2.9, 39.2, 4.05}, {-3, 40, 4});

  m.landmarks.clear();
  EXPECT_THROW(writeControlLines(m, f.path), std::runtime_error);
  m.loops = {{160, 40}};
  EXPECT_EQ(writeControlLines(m, f.path).loops, 1u);
  same(linesOn("LOOP_CLOSURES", f.path).at(0), m.trajectory[160].position, m.trajectory[40].position);
}
TEST(ControlLines, ShowWhatAdjustIsGoingToCorrect) {
  Map m = outAndBack();
  for (const auto& [k, off] : {std::pair{10, 0.1}, {50, -0.1}, {90, 0.1}})
    m.landmarks.push_back(seenAt(m, "P" + std::to_string(k), {{std::size_t(k), {off, 0, 0}}}, {-3, double(k), 4}));
  m.origin.reset();
  File f;
  const ControlLines n = writeControlLines(m, f.path);
  EXPECT_TRUE(n.preview && n.differences == 3 && !m.origin);
  const Adjustment a = adjust(m);
  const auto off = linesOn("DIFFERENCES", f.path);
  ASSERT_EQ(off.size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR((Vector3d(off[i][0], off[i][1], off[i][2]) - Vector3d(off[i][3], off[i][4], off[i][5])).norm(),
                a.errors[i].before, 3e-4);
    EXPECT_GT(a.errors[i].before, 0.05);
  }
  // The same, seen from the map: the control points moved to it rather than it to them.
  const auto ties = controlTies(m);
  ASSERT_EQ(ties.size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    const Vector3d shown = m.trajectory[ties[i].keyframe].transform() * ties[i].local;
    ASSERT_TRUE(ties[i].control);
    EXPECT_NEAR((*ties[i].control - shown).norm(), a.errors[i].before, 1e-6);
  }
  m.landmarks.resize(1);  // one point does not say where the map is
  EXPECT_FALSE(controlTies(m).at(0).control);
  const ControlLines one = writeControlLines(m, f.path);
  EXPECT_TRUE(!one.preview && one.leads == 1 && one.differences == 0);
}
TEST(PointErrors, OnlyWhereTheyMeanSomething) {
  Map m = outAndBack();
  m.landmarks.push_back({"not surveyed", {{10, kPost}}, {}});
  m.landmarks.push_back({"not placed", {}, Vector3d(1, 2, 3)});
  EXPECT_TRUE(pointErrors(m).empty());
  EXPECT_FALSE(has(surveyReport(m, {}), "Trajectory errors"));
  m.landmarks.push_back(seenAt(m, "flat", {{10, {0.1, 0, 7}}}, {-3, 10, 4}));
  m.landmarks.back().hasHeight = false;
  const auto e = pointErrors(m);
  ASSERT_EQ(e.size(), 1u);
  EXPECT_EQ(e[0].error.z(), 0);
  EXPECT_TRUE(has(surveyReport(m, {}), "<td>–</td>"));
  m.origin.reset();
  EXPECT_TRUE(pointErrors(m).empty());
  // A scanner that never moves has no direction of travel.
  Map still = outAndBack();
  for (auto& p : still.trajectory) p.position.setZero();
  still.landmarks.push_back(seenAt(still, "S", {{10, {0.1, 0, 0}}}, {3, 1, 0}));
  EXPECT_EQ(pointErrors(still).at(0).ahead, 0);
  EXPECT_FALSE(has(surveyReport(still, {}), "nan"));
}
TEST(PointErrors, ShowThePathItselfAfterAdjust) {
  Map m = outAndBack();
  for (const auto& [k, off] : {std::pair{5, 0.0}, {50, 0.4}, {95, 0.0}, {150, 0.0}, {195, 0.0}})
    m.landmarks.push_back(
        seenAt(m, "P" + std::to_string(k), {{std::size_t(k), {off, 0, 0}}}, m.trajectory[std::size_t(k)].transform() * kPost));
  m.landmarks[4].check = true;
  const Map after = adjust(m).map;
  const auto e = pointErrors(after);
  ASSERT_EQ(e.size(), 5u);
  EXPECT_TRUE(e[4].check);
  for (const auto& p : e) ASSERT_TRUE(p.before);
  EXPECT_GT(e[1].before->norm(), 0.2);
  EXPECT_LT(e[1].error.norm(), 0.05);
  const std::string html = surveyReport(after, {});
  for (const char* text :
       {"Trajectory errors at surveyed points</h2>", "The path itself, before Adjust", "Control points, after Adjust",
        "Check points, after Adjust", "<h3>Before Adjust</h3>", "Horizontal error along the path"})
    EXPECT_TRUE(has(html, text)) << text;
  EXPECT_FALSE(has(html, "nan"));
}
TEST(PointErrors, AreHonestAboutWhatShapedThePath) {
  Map m = outAndBack();
  for (const std::size_t k : {5, 50, 95})
    m.landmarks.push_back(seenAt(m, "P" + std::to_string(k), {{k, {0.01, 0, 0}}}, m.trajectory[k].transform() * kPost));
  m.landmarks[1].check = m.landmarks[2].check = true;
  m.history.landmarks = {{"P50", {}, false}};  // bent the path before it became a check point
  const auto e = pointErrors(m);
  EXPECT_TRUE(!e[0].shaped && e[1].shaped && !e[2].shaped);
  const std::string html = surveyReport(m, {});
  EXPECT_TRUE(has(html, "<td>P50</td><td>Check, not independent</td>") && has(html, "<td>P95</td><td>Check</td>"));
  EXPECT_TRUE(has(html, "<td>Check points that are not independent</td><td>1</td>"));
  EXPECT_TRUE(has(html, "Earlier adjustments had already bent the path"));
  // After a correction, Adjust does not start from the path that the scans gave.
  m.history.landmarks.clear();
  m.history.corrected = true;
  m.unadjusted = m.trajectory;
  const std::string corrected = surveyReport(m, {});
  EXPECT_TRUE(has(corrected, "The path before the last Adjust") &&
              has(corrected, "had been corrected to a reference trajectory"));
  EXPECT_FALSE(has(corrected, "The path itself") || has(corrected, "the error of the path itself"));
}
TEST(PointErrors, FindAnErrorThatKeepsGrowing) {
  const auto with = [](const std::vector<double>& sizes) {
    std::vector<PointError> out;
    for (std::size_t i = 0; i < sizes.size(); ++i) {
      PointError e{};
      e.name = "P" + std::to_string(i), e.distance = 50 * double(i), e.error = {0, sizes[i], 0};
      out.push_back(e);
    }
    return out;
  };
  const auto g = growingError(with({0.05, 0.01, 0.04, 0.09, 0.15, 0.2, 0.05}));
  ASSERT_TRUE(g);
  EXPECT_TRUE(g->first == 1 && g->last == 5 && !g->height);
  EXPECT_NEAR(g->to, 0.2, 1e-9);
  EXPECT_FALSE(growingError(with({0.01, 0.05, 0.1, 0.15, 0.02, 0.05, 0.1})));  // four in a row happen by chance
  EXPECT_FALSE(growingError(with({0.001, 0.002, 0.003, 0.004, 0.005})));       // as exact as points are picked
  EXPECT_FALSE(growingError(with({0.20, 0.21, 0.22, 0.23, 0.24})));            // off all along, which is not drift
  EXPECT_FALSE(growingError({}));
  auto before = with({0.3, 0.1, 0.1, 0.1, 0.1});  // what Adjust left does not matter if the path itself is known
  for (std::size_t i = 0; i < 5; ++i) before[i].before = Vector3d(0.1 * double(i), 0, 0);
  EXPECT_TRUE(growingError(before));
  for (auto& e : before) e.distance = 7;  // all seen from one place
  EXPECT_FALSE(growingError(before));
}
TEST(PointErrors, ChanceIsNotDrift) {
  std::mt19937 random(5);
  std::normal_distribution<double> error(0, 0.05);
  for (const std::size_t n : {5u, 10u, 30u, 60u}) {
    int found = 0;
    for (int i = 0; i < 1000; ++i) {
      std::vector<PointError> all(n);
      for (std::size_t k = 0; k < n; ++k)
        all[k].distance = double(k), all[k].hasHeight = true, all[k].error = {error(random), error(random), error(random)};
      found += growingError(all).has_value();
    }
    EXPECT_LT(found, 80) << n;
  }
}
TEST(PointErrors, HeightsAreJudgedByThemselves) {
  // Every other point has no height. The horizontal errors do not grow.
  std::vector<PointError> all(12);
  for (std::size_t k = 0; k < all.size(); ++k) {
    all[k].distance = double(k), all[k].hasHeight = k % 2 == 0;
    all[k].error = {0.03, 0, all[k].hasHeight ? 0.02 * double(k) : 0};
  }
  const auto g = growingError(all);
  ASSERT_TRUE(g);
  EXPECT_TRUE(g->height && g->first == 0 && g->last == 10);
  EXPECT_NEAR(g->to, 0.2, 1e-9);
}
TEST(PointErrors, ReportSaysWhereTheErrorGrows) {
  Map m = outAndBack();
  for (int i = 0; i < 5; ++i) {
    const std::size_t k = std::size_t(10 + 20 * i);
    m.landmarks.push_back(seenAt(m, "P" + std::to_string(i), {{k, {0.05 * i, 0, 0}}}, m.trajectory[k].transform() * kPost));
  }
  EXPECT_TRUE(has(surveyReport(m, {}),
                  "The horizontal error keeps growing from P0 (10 m along the path) to P4 (90 m): from 0.000 to 0.200 m"));
  m.units = Units::UsSurveyFeet;
  const std::string feet = surveyReport(m, {});
  EXPECT_TRUE(has(feet, "from 0.000 to 0.656 US ft"));
  EXPECT_TRUE(has(feet, "Along path (US ft)") && has(feet, "+0.656"));
}
TEST(PointErrors, AsCsvInTheMapsUnits) {
  Map m = outAndBack();
  m.landmarks.push_back(seenAt(m, "A", {{40, {0.3048, 0, -0.3048}}}, {-3, 40, 4}));
  m.landmarks.push_back(seenAt(m, "B", {{60, {0.1, 0, 0}}}, {-3, 60, 4}));
  m.landmarks.back().hasHeight = false, m.landmarks.back().check = true;
  m.units = Units::UsSurveyFeet;
  const File file;
  writePointErrors(m, file.path);
  std::vector<std::vector<std::string>> rows;
  readLines(file.path, [&](std::size_t, const std::string& line) { rows.push_back(splitCells(line)); });
  ASSERT_EQ(rows.size(), 3u);
  for (const auto& r : rows) EXPECT_EQ(r.size(), rows[0].size());
  EXPECT_EQ(rows[1][0], "A");
  EXPECT_EQ(rows[1][1], "control");
  EXPECT_EQ(rows[1][4], "40");
  EXPECT_NEAR(std::stod(rows[1][6]), 40 * 3937.0 / 1200, 0.001);
  EXPECT_NEAR(std::stod(rows[1][8]), 1, 1e-3);
  EXPECT_NEAR(std::stod(rows[1][10]), -1, 1e-3);
  EXPECT_EQ(rows[1][14], "");  // never adjusted
  EXPECT_TRUE(rows[2][1] == "check" && rows[2][10].empty());
  m.landmarks[0].seen.push_back({150, kPost});
  adjust(m);  // can be adjusted, and then the last columns are filled
  writePointErrors(adjust(m).map, file.path);
  rows.clear();
  readLines(file.path, [&](std::size_t, const std::string& line) { rows.push_back(splitCells(line)); });
  EXPECT_EQ(rows.back().size(), rows[0].size());
  EXPECT_FALSE(rows[1][14].empty());
}
TEST(PointErrors, ReportNamesTheReferencesOwnSystem) {
  Map m = outAndBack();
  m.epsg = 32619;
  Track track = trackOf(m);
  EXPECT_EQ(convertedFrom(track, m), "");
  EXPECT_EQ(convertedFrom(asPlaces(track), m), "latitude and longitude (WGS 84)");
  const Track other = inGrid(track, 26986);
  EXPECT_EQ(convertedFrom(other, m), "NAD83 / Massachusetts Mainland (EPSG:26986)");
  ReportDetails d;
  d.comparison = compare(m, referenceFor(m, other)), d.reference = "flight.csv", d.referenceSystem = convertedFrom(other, m);
  EXPECT_TRUE(has(surveyReport(m, d), "converted from NAD83 / Massachusetts Mainland (EPSG:26986)."));
  d.referenceSystem.clear();
  EXPECT_FALSE(has(surveyReport(m, d), "converted from"));
  m.origin.reset();
  EXPECT_EQ(convertedFrom(other, m), "");  // the shapes are compared
}
TEST(PointErrors, PartsLeftOutAreShownButNotCounted) {
  Map m = outAndBack();
  m.landmarks = {seenAt(m, "both", {{20, {0.1, 0, 0.2}}}, {-3, 20, 4}), seenAt(m, "flat", {{40, {0.1, 0, 7.25}}}, {-3, 40, 4}),
                 seenAt(m, "high", {{60, {8.25, 0, 0.2}}}, {-3, 60, 4})};
  setCorrections(m.landmarks[1], true, false);
  setCorrections(m.landmarks[2], false, true);
  const Accuracy a = accuracy(m, false);
  EXPECT_TRUE(a.points == 3 && a.horizontals == 2 && a.heights == 2);
  EXPECT_NEAR(a.horizontal, 0.1, 1e-6);
  EXPECT_NEAR(a.height, 0.2, 1e-6);
  const auto e = pointErrors(m);
  EXPECT_NEAR(e[1].error.z(), 7.25, 1e-6);
  EXPECT_FALSE(e[1].countsHeight() || e[2].horizontal);

  const File file;
  writePointErrors(m, file.path);
  std::string text;
  readLines(file.path, [&](std::size_t, const std::string& line) { text += line + "\n"; });
  EXPECT_TRUE(has(text, "both,control,") && has(text, "flat,horizontal,") && has(text, "high,vertical,")) << text;

  for (auto& l : m.landmarks) l.used = true;
  const std::string html = surveyReport(m, {});
  // Three passes: typical and largest error of what counts.
  EXPECT_TRUE(has(html, "<td>Control points</td><td>3</td><td>0.100</td><td>0.100</td><td>0.200</td><td>0.200</td>"));
  EXPECT_TRUE(has(html, "Control, horizontal only") && has(html, "Control point, height only") && has(html, "Corrects"));
  EXPECT_TRUE(has(html, "7.25") && has(html, "8.25"));  // in the lines of the points themselves
  for (auto& l : m.landmarks) setCorrections(l, true, true);
  EXPECT_FALSE(has(surveyReport(m, {}), "Corrects"));
}
TEST(ControlTies, SayWhatAdjustDoesWithThePoint) {
  Map m;
  m.trajectory = {{0, {0, 0, 0}, {0, 0, 0}}, {1, {1, 0, 0}, {0, 0, 0}}};
  const Eigen::Vector3d surveyed(1, 2, 3);
  m.landmarks = {{"control", {{0, {0, 1, 0}}}, surveyed},
                 {"check", {{0, {0, 1, 0}}}, surveyed, true, true},
                 {"ignored", {{1, {0, 1, 0}}}, surveyed},
                 {"height", {{1, {0, 1, 0}}}, surveyed},
                 {"tie", {{1, {0, 1, 0}}}, {}}};
  m.landmarks[2].horizontal = m.landmarks[2].vertical = false;
  m.landmarks[3].horizontal = false;
  const auto ties = controlTies(m);
  ASSERT_EQ(ties.size(), 5u);
  EXPECT_EQ(ties[0].role, TieRole::Control);
  EXPECT_EQ(ties[1].role, TieRole::Check);
  EXPECT_EQ(ties[2].role, TieRole::Check);
  EXPECT_EQ(ties[3].role, TieRole::Control);
  EXPECT_EQ(ties[4].role, TieRole::None);  // not surveyed
}
