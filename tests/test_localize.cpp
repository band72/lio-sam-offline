// plugins/localize: turn, shift and if asked scale the finished map so that its points get the coordinates they must have.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "localize.hpp"
#include "lio_sam_offline/landmarks.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_maker.hpp"

using namespace lio_sam_offline;
using Eigen::Vector2d, Eigen::Vector3d;
namespace fs = std::filesystem;

namespace {

constexpr double kTurn = 0.6;
const Vector3d kShift(500123.456, 4649876.321, 37.25);  // UTM-sized

// Where a point at `p` of the map belongs.
Vector3d truth(const Vector3d& p, double k = 1) {
  const Vector3d q = Eigen::AngleAxisd(kTurn, Vector3d::UnitZ()) * p;
  return Vector3d(k * q.x(), k * q.y(), q.z()) + kShift;
}

LocalizePoint pair(const std::string& name, const Vector3d& source, double k = 1) { return {name, source, truth(source, k)}; }

std::string refusal(const std::vector<LocalizePoint>& points, bool scale) {
  try {
    solveLocalization(points, scale);
  } catch (const std::exception& e) {
    return e.what();
  }
  return "";
}

bool says(const std::vector<std::string>& notes, const std::string& what) {
  for (const auto& n : notes)
    if (n.find(what) != std::string::npos) return true;
  return false;
}

}  // namespace

TEST(Localize, TwoPointsGiveTurnAndShift) {
  const auto s = solveLocalization({pair("A", {0, 0, 1}), pair("B", {80, 10, 2})}, false);
  EXPECT_NEAR(s.turn, kTurn, 1e-9);
  EXPECT_DOUBLE_EQ(s.scale, 1);
  EXPECT_NEAR(s.rise, kShift.z(), 1e-9);
  EXPECT_LT((s.apply({33, -7, 4}) - truth({33, -7, 4})).norm(), 1e-6);
  const Eigen::Rotation2Dd r(s.turn);
  EXPECT_LT((s.scale * (r * Vector2d(33, -7)) + s.translation() - truth({33, -7, 4}).head<2>()).norm(), 1e-6);
  EXPECT_LT(s.rmsHorizontal, 1e-6);
  EXPECT_TRUE(says(s.notes, "fewest"));
}

TEST(Localize, ThreeAndMoreGiveTheScaleToo) {
  for (const double k : {1.0004, 0.9996}) {
    std::vector<LocalizePoint> points{pair("A", {0, 0, 0}, k), pair("B", {90, 0, 1}, k), pair("C", {40, 60, 3}, k)};
    const auto three = solveLocalization(points, true);
    EXPECT_NEAR(three.scale, k, 1e-9);
    EXPECT_NEAR(three.turn, kTurn, 1e-9);
    EXPECT_LT((three.apply({10, 20, 0}) - truth({10, 20, 0}, k)).norm(), 1e-6);
    points.push_back(pair("D", {-20, 35, 1}, k));
    const auto four = solveLocalization(points, true);
    EXPECT_NEAR(four.scale, k, 1e-9);
    EXPECT_FALSE(says(four.notes, "fewest"));
    EXPECT_FALSE(says(four.notes, "scale"));  // 400 ppm is ordinary
  }
}

TEST(Localize, LeastSquaresSpreadsWhatDoesNotFit) {
  // A square whose targets are pushed outwards at two opposite corners: the middle and the turn stay.
  std::vector<LocalizePoint> points{{"A", {0, 0, 0}, {0, 0, 0}},
                                    {"B", {10, 0, 0}, {10.1, -0.1, 0}},
                                    {"C", {10, 10, 0}, {10, 10, 0}},
                                    {"D", {0, 10, 0}, {-0.1, 10.1, 0}}};
  const auto s = solveLocalization(points, false);
  EXPECT_NEAR(s.turn, 0, 1e-9);
  ASSERT_EQ(s.residuals.size(), 4u);
  EXPECT_NEAR(s.residuals[1].east, -0.1, 1e-9);  // map minus target
  EXPECT_NEAR(s.residuals[1].north, 0.1, 1e-9);
  EXPECT_NEAR(s.rmsHorizontal, 0.1, 1e-9);
}

TEST(Localize, PointsMayConstrainOnlySomeParts) {
  auto a = pair("A", {0, 0, 1}), b = pair("B", {70, 20, 5}), h = pair("H", {30, 40, 2}), mark = pair("M", {5, 5, 9});
  a.height = b.height = false;  // 2D
  a.target.z() = b.target.z() = -999;
  h.horizontal = false;  // height only: its x and y are not used
  h.target.head<2>() += Vector2d(1000, -1000);
  h.target.z() += 0.03;
  mark.horizontal = false;
  mark.target.z() -= 0.01;
  const auto s = solveLocalization({a, h, b, mark}, false);
  EXPECT_NEAR(s.turn, kTurn, 1e-9);
  EXPECT_NEAR(s.rise, kShift.z() + 0.01, 1e-9);
  EXPECT_EQ(s.horizontals, 2u);
  EXPECT_EQ(s.heights, 2u);
  EXPECT_NEAR(s.rmsHeight, 0.02, 1e-9);
  for (const auto& r : s.residuals) EXPECT_EQ(r.horizontal, r.name == "A" || r.name == "B") << r.name;
  for (const auto& r : s.residuals) EXPECT_EQ(r.height, r.name == "H" || r.name == "M") << r.name;
}

TEST(Localize, WithoutHeightsTheHeightsStay) {
  auto a = pair("A", {0, 0, 1}), b = pair("B", {70, 20, 5});
  a.height = b.height = false;
  const auto s = solveLocalization({a, b}, false);
  EXPECT_EQ(s.rise, 0);
  EXPECT_TRUE(says(s.notes, "heights were not changed"));
}

TEST(Localize, KeepsMillimetresInLargeCoordinates) {
  // Already in a grid: a small correction about points millions of metres from zero.
  const Vector3d far(612345.678, 5812345.432, 100);
  std::vector<LocalizePoint> points;
  for (const Vector3d& p : {Vector3d(0, 0, 0), Vector3d(25, 3, 0), Vector3d(7, 31, 0)}) {
    const Vector3d moved = Eigen::AngleAxisd(1e-4, Vector3d::UnitZ()) * p;
    points.push_back({"P" + std::to_string(points.size()), far + p, far + Vector3d(0.25, -0.5, 0.1) + 1.0001 * moved});
  }
  const auto s = solveLocalization(points, true);
  for (const auto& p : points) EXPECT_LT((s.apply(p.source) - p.target).head<2>().norm(), 1e-6) << p.name;
}

TEST(Localize, RefusesWhatCannotBeSolved) {
  const auto a = pair("A", {0, 0, 0}), b = pair("B", {50, 0, 0}), c = pair("C", {0, 50, 0});
  EXPECT_NE(refusal({}, false).find("at least 2"), std::string::npos);
  EXPECT_NE(refusal({a}, false).find("at least 2"), std::string::npos);
  auto heightOnly = b;
  heightOnly.horizontal = false;
  EXPECT_NE(refusal({a, heightOnly}, false).find("at least 2"), std::string::npos);
  EXPECT_EQ(refusal({a, b}, false), "");
  EXPECT_NE(refusal({a, b}, true).find("at least 3"), std::string::npos);
  // Sources, or targets, at one place
  auto near = pair("N", {0.2, 0.1, 0});
  EXPECT_NE(refusal({a, near}, false).find("apart"), std::string::npos);
  auto sameTarget = b;
  sameTarget.target = a.target;
  EXPECT_NE(refusal({a, sameTarget}, false).find("apart"), std::string::npos);
  auto sameSource = b;
  sameSource.source = a.source;
  EXPECT_NE(refusal({a, sameSource}, false).find("apart"), std::string::npos);
  EXPECT_NE(refusal({a, near, b}, true).find("at least 3"), std::string::npos);  // two places are not three
  EXPECT_EQ(refusal({a, b, c}, true), "");
  // Targets mirrored, so that no turn is better than another
  const std::vector<LocalizePoint> mirrored{{"E", {10, 0, 0}, {10, 0, 0}},
                                            {"W", {-10, 0, 0}, {-10, 0, 0}},
                                            {"N", {0, 10, 0}, {0, -10, 0}},
                                            {"S", {0, -10, 0}, {0, 10, 0}}};
  EXPECT_NE(refusal(mirrored, false).find("turn"), std::string::npos);
}

TEST(Localize, WarnsOfADistanceThatDiffersAndOfAnOddScale) {
  auto a = pair("A", {0, 0, 0}), b = pair("B", {100, 0, 0}, 1.001);
  b.target = a.target + 1.001 * (truth({100, 0, 0}) - a.target);
  const auto s = solveLocalization({a, b}, false);
  EXPECT_TRUE(says(s.notes, "0.100 m"));  // further apart by
  EXPECT_NEAR(s.rmsHorizontal, 0.05, 1e-6);
  const auto feet =
      solveLocalization({pair("A", {0, 0, 0}, 3.28), pair("B", {50, 0, 0}, 3.28), pair("C", {0, 50, 0}, 3.28)}, true);
  EXPECT_TRUE(says(feet.notes, "ppm"));
  EXPECT_TRUE(says(feet.notes, "units"));
}

TEST(Localize, CheckPointsTakeNoPart) {
  auto a = pair("A", {0, 0, 0}), b = pair("B", {60, 0, 0}), x = pair("X", {30, 30, 0});
  x.check = true;
  x.target += Vector3d(0.3, 0.4, 0.5);
  const auto s = solveLocalization({x, a, b}, false);
  EXPECT_NEAR(s.turn, kTurn, 1e-9);
  EXPECT_LT(s.rmsHorizontal, 1e-6);
  EXPECT_LT(s.rmsHeight, 1e-6);
  ASSERT_EQ(s.residuals.size(), 3u);
  const auto& r = s.residuals.back();
  EXPECT_EQ(r.name, "X");
  EXPECT_TRUE(r.check);
  EXPECT_NEAR(r.east, -0.3, 1e-8);
  EXPECT_NEAR(r.north, -0.4, 1e-8);
  EXPECT_NEAR(r.up, -0.5, 1e-8);
  EXPECT_NE(refusal({a, x}, false).find("at least 2"), std::string::npos);
}

namespace {

// A curved, tilted path with points and three landmarks, as recorded: not in any coordinates.
Map recorded() {
  std::vector<TrajectoryPoint> path;
  for (int i = 0; i <= 40; ++i)
    path.push_back({double(i), {2.0 * i, 0.01 * i * i, 0.05 * i}, {0.02, -0.03, 0.01 * i}, 1000000000LL * i});
  Map map = makeMap(path, {{1, 2, 0.5}}, {{0, -3, -1}, {5, 1, 2}});
  for (const int k : {0, 20, 40}) {
    Landmark l{"P" + std::to_string(k), {{std::size_t(k), {3, 4, 1}}}, {}};
    if (k == 20) l.seen.push_back({21, path[21].transform().inverse() * positionOf(map, l.seen[0])});
    map.landmarks.push_back(l);
  }
  for (int k = 0; k < 40; ++k)
    map.scans.push_back({1000000000LL * k + 500000000LL, std::uint32_t(k),
                         Eigen::Translation3d(1, 0.2, 0) * Eigen::AngleAxisd(0.1, Vector3d::UnitZ())});
  map.unadjusted = map.trajectory;
  return map;
}

Vector3d full(const Map& map, const Vector3d& p) { return p + map.origin.value_or(Vector3d::Zero()); }
Vector3d pointOf(const Map& map, std::size_t i) { return full(map, (*map.cloud)[i].getVector3fMap().cast<double>()); }
Vector3d landmarkAt(const Map& map, const Landmark& l) {
  Vector3d sum = Vector3d::Zero();
  for (const auto& s : l.seen) sum += positionOf(map, s) / double(l.seen.size());
  return full(map, sum);
}

std::vector<Landmark> targetsOf(const Map& map, double k) {
  std::vector<Landmark> out;
  for (const auto& l : map.landmarks) out.push_back({l.name, {}, truth(landmarkAt(map, l), k)});
  return out;
}

void expectLocalized(const Map& was, const Map& now, double k, double tolerance) {
  ASSERT_TRUE(now.origin);
  ASSERT_EQ(now.cloud->size(), was.cloud->size());
  for (std::size_t i = 0; i < was.cloud->size(); i += 7)
    EXPECT_LT((pointOf(now, i) - truth(pointOf(was, i), k)).norm(), tolerance) << i;
  ASSERT_EQ(now.trajectory.size(), was.trajectory.size());
  for (std::size_t i = 0; i < was.trajectory.size(); i += 5) {
    EXPECT_LT((full(now, now.trajectory[i].position) - truth(full(was, was.trajectory[i].position), k)).norm(), tolerance) << i;
    const Eigen::Matrix3d turned = Eigen::AngleAxisd(kTurn, Vector3d::UnitZ()) * was.trajectory[i].transform().linear();
    EXPECT_LT((now.trajectory[i].transform().linear() - turned).norm(), 1e-5) << i;  // turned, never tilted
  }
  ASSERT_EQ(now.landmarks.size(), was.landmarks.size());
  for (std::size_t i = 0; i < was.landmarks.size(); ++i)
    for (std::size_t j = 0; j < was.landmarks[i].seen.size(); ++j)
      EXPECT_LT(
          (full(now, positionOf(now, now.landmarks[i].seen[j])) - truth(full(was, positionOf(was, was.landmarks[i].seen[j])), k))
              .norm(),
          tolerance);
  // Scans that are no keyframes stay where they were among the points.
  const auto before = scanPoses(was), after = scanPoses(now);
  for (std::size_t i = 0; i < before.size(); i += 3)
    EXPECT_LT((full(now, after[i].translation()) - truth(full(was, before[i].translation()), k)).norm(), tolerance) << i;
}

LocalizeOptions scaled() {
  LocalizeOptions o;
  o.scale = true;
  return o;
}

}  // namespace

TEST(Localize, MovesEverythingInTheMapAlike) {
  const Map map = recorded();
  const Vector3d first = pointOf(map, 0);
  const double k = 1.05;  // far more than real, so that anything left out shows
  const LocalizePlan plan = planLocalization(map, targetsOf(map, k), scaled());
  const Map out = applyLocalization(map, plan);
  EXPECT_EQ(pointOf(map, 0), first);  // the input stays
  EXPECT_FALSE(map.origin);
  expectLocalized(map, out, k, 2e-3);
  for (std::size_t i = 0; i < out.trajectory.size(); i += 5)
    EXPECT_LT((full(out, out.unadjusted[i].position) - truth(map.unadjusted[i].position, k)).norm(), 1e-3);
  for (const auto& l : out.landmarks) EXPECT_LT(surveyError(out, l).value_or(1), 1e-4) << l.name;
  ASSERT_TRUE(out.history.localized);
  EXPECT_EQ(out.history.localized->times, 1);
  EXPECT_NEAR(out.history.localized->scale, k, 1e-9);
  EXPECT_NEAR(out.history.localized->turn, kTurn, 1e-9);
  EXPECT_EQ(out.history.placedBy.size(), 3u);
  EXPECT_NE(describeLocalization(plan, {1, "m", "metres"}).find("ppm"), std::string::npos);
}

TEST(Localize, IsNotAppliedTwiceUnlessAskedTo) {
  const Map map = recorded();
  const auto targets = targetsOf(map, 1);
  const Map once = applyLocalization(map, planLocalization(map, targets));
  try {
    planLocalization(once, targets);
    FAIL() << "localized twice";
  } catch (const std::exception& e) {
    EXPECT_NE(std::string(e.what()).find("already"), std::string::npos) << e.what();
  }
  LocalizeOptions again = scaled();
  again.again = true;
  std::vector<Landmark> further = targets;
  for (auto& l : further) *l.surveyed = kShift + 1.002 * (*l.surveyed - kShift);
  const Map twice = applyLocalization(once, planLocalization(once, further, again));
  ASSERT_TRUE(twice.history.localized);
  EXPECT_EQ(twice.history.localized->times, 2);
  EXPECT_NEAR(twice.history.localized->scale, 1.002, 1e-6);
}

TEST(Localize, TypedSourcesStandInForPlacedPoints) {
  Map map = recorded();
  map.landmarks.clear();
  LocalizeOptions o;
  std::vector<Landmark> targets;
  for (const Vector3d& p : {Vector3d(0, 0, 0), Vector3d(60, 8, 1)}) {
    const std::string name = "T" + std::to_string(targets.size());
    o.sources.push_back({name, {}, p});
    targets.push_back({name, {}, truth(p)});
  }
  const Map out = applyLocalization(map, planLocalization(map, targets, o));
  EXPECT_LT((pointOf(out, 3) - truth(pointOf(map, 3))).norm(), 2e-3);
}

TEST(Localize, SaysWhichPointsItCannotUse) {
  const Map map = recorded();
  auto targets = targetsOf(map, 1);
  targets.push_back({"elsewhere", {}, Vector3d(1, 2, 3)});
  const LocalizePlan plan = planLocalization(map, targets);
  EXPECT_TRUE(says(plan.solution.notes, "elsewhere"));
  EXPECT_EQ(plan.solution.horizontals, 3u);
}

TEST(Localize, TheReportSaysThatTheMapWasLocalized) {
  const Map map = recorded();
  const Map moved = applyLocalization(map, planLocalization(map, targetsOf(map, 1)));
  const std::string plain = surveyReport(moved, {});
  EXPECT_NE(plain.find("then localized"), std::string::npos);
  EXPECT_EQ(plain.find("scaled horizontally"), std::string::npos);
  const Map wide = applyLocalization(map, planLocalization(map, targetsOf(map, 1.0005), scaled()));
  const std::string report = surveyReport(wide, {});
  EXPECT_NE(report.find("scaled horizontally by 1.000500"), std::string::npos);
  EXPECT_EQ(report.find("No scale is estimated"), std::string::npos);
  EXPECT_EQ(surveyReport(map, {}).find("localized"), std::string::npos);
}

TEST(Localize, AnotherGridDropsTheNameOfTheOldOne) {
  // In UTM, then to a site grid: the old system's name and coordinates no longer apply.
  Map map = recorded();
  map = applyLocalization(map, planLocalization(map, targetsOf(map, 1)));
  map.epsg = 32619;
  map.history.localized.reset();
  map.landmarks.push_back({"old", {}, Vector3d(500000, 4650000, 10)});
  std::vector<Landmark> site;
  for (const auto& l : map.landmarks)
    if (l.name != "old") site.push_back({l.name, {}, Vector3d(*l.surveyed - kShift + Vector3d(1000, 5000, 0))});
  const LocalizePlan plan = planLocalization(map, site);
  EXPECT_TRUE(plan.newFrame);
  EXPECT_EQ(plan.epsg, 0);
  ASSERT_EQ(plan.dropped, std::vector<std::string>{"old"});
  const Map out = applyLocalization(map, plan);
  EXPECT_EQ(out.epsg, 0);
  EXPECT_FALSE(out.landmarks.back().surveyed);
  for (const auto& p : out.history.placedBy) EXPECT_LT(p.surveyed->x(), 2000);
  // The same control again, a few centimetres off, is the same system.
  std::vector<Landmark> nudged;
  for (const auto& l : map.landmarks)
    if (l.name != "old") nudged.push_back({l.name, {}, Vector3d(*l.surveyed + Vector3d(0.02, 0.01, 0))});
  const LocalizePlan same = planLocalization(map, nudged);
  EXPECT_FALSE(same.newFrame);
  EXPECT_EQ(same.epsg, 32619);
  EXPECT_TRUE(same.dropped.empty());
}

namespace {

// A map that Adjust placed with its three landmarks, in grid coordinates.
Map adjusted() {
  Map map = applyLocalization(recorded(), planLocalization(recorded(), targetsOf(recorded(), 1)));
  map.history = {};
  for (auto& l : map.landmarks) {
    l.used = true;
    map.history.placedBy.push_back({l.name, l.surveyed, true});
  }
  return map;
}

bool remembers(const Map& map, const std::string& name, const Vector3d& at) {
  for (const auto& p : map.history.localizedFrom)
    if (p.name == name && p.surveyed && (*p.surveyed - at).norm() < 0.002) return true;
  return false;
}

}  // namespace

// A control point is not an independent check afterwards, whatever it is called and whatever coordinates it now has.
TEST(LocalizeReview, WhatShapedTheMapIsRememberedInTheNewCoordinatesToo) {
  for (const double shift : {50.0, 100000.0}) {
    const Map map = adjusted();
    std::vector<Landmark> site;  // two of the three, in other coordinates
    for (const auto& l : map.landmarks)
      if (l.name != "P20") site.push_back({l.name, {}, Vector3d(*l.surveyed + Vector3d(shift, 0, 0))});
    const Map out = applyLocalization(map, planLocalization(map, site));
    const Vector3d was = *map.landmarks[1].surveyed;
    EXPECT_TRUE(remembers(out, "P20", was)) << shift;
    EXPECT_TRUE(remembers(out, "P20", was + Vector3d(shift, 0, 0))) << shift;
    for (const auto& p : out.history.placedBy) EXPECT_TRUE(p.surveyed) << p.name;
  }
}

TEST(LocalizeReview, ThePointsThatSetTheScaleStayShaping) {
  const Map map = recorded();
  const Map wide = applyLocalization(map, planLocalization(map, targetsOf(map, 1.0005), scaled()));
  LocalizeOptions again;
  again.again = true;
  auto two = targetsOf(map, 1.0005);
  two.erase(two.begin() + 1);
  const Map out = applyLocalization(wide, planLocalization(wide, two, again));
  EXPECT_TRUE(remembers(out, "P20", *targetsOf(map, 1.0005)[1].surveyed));
  const std::string folder = (fs::temp_directory_path() / "localize_remembers").string();
  saveMap(out, folder);
  EXPECT_TRUE(remembers(openMap(folder), "P20", *targetsOf(map, 1.0005)[1].surveyed));
  fs::remove_all(folder);
}

TEST(LocalizeReview, TheSystemNamedIsTheSystemUsed) {
  Map map = adjusted();
  map.epsg = 32619;
  std::vector<Landmark> moved;
  for (const auto& l : map.landmarks)
    if (l.name != "P20") moved.push_back({l.name, {}, Vector3d(*l.surveyed + Vector3d(150, 0, 0))});
  LocalizeOptions o;
  o.epsg = 32619;
  const LocalizePlan same = planLocalization(map, moved, o);
  EXPECT_FALSE(same.newFrame);
  EXPECT_TRUE(same.dropped.empty());
  EXPECT_TRUE(says(same.solution.notes, "P20"));  // its coordinates were not changed, and that is said
}

TEST(LocalizeReview, PointsThatDoNotFitAreSaidOrRefused) {
  const Map map = recorded();
  const auto worse = [&](double k) {
    auto targets = targetsOf(map, 1);
    for (auto& l : targets) l.surveyed->head<2>() = kShift.head<2>() + k * (l.surveyed->head<2>() - kShift.head<2>());
    return targets;
  };
  EXPECT_TRUE(says(planLocalization(map, worse(1.002)).solution.notes, "ppm"));
  try {
    planLocalization(map, worse(3.28));  // feet for metres
    FAIL() << "written although nothing fits";
  } catch (const std::exception& e) {
    EXPECT_NE(std::string(e.what()).find("do not fit"), std::string::npos) << e.what();
  }
}

TEST(LocalizeReview, ANorthingFirstFileIsRefused) {
  const std::string path = (fs::temp_directory_path() / "localize_pnez.csv").string();
  std::ofstream(path) << "name,northing,easting,elevation\nA,3352200,436500,10\n";
  EXPECT_THROW(readLandmarks(path, 1), std::runtime_error);
  fs::remove(path);
}

class LocalizeFiles : public ::testing::Test {
 protected:
  fs::path dir =
      fs::temp_directory_path() / ("localize_" + std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
  void SetUp() override { fs::remove_all(dir), fs::create_directories(dir); }
  void TearDown() override { fs::remove_all(dir); }
  std::string at(const char* name) const { return (dir / name).string(); }

  std::string control(const Map& map, double k) const {
    std::ofstream out(at("control.csv"));
    out.precision(12);
    out << "name,x,y,z\n";
    for (const auto& l : targetsOf(map, k))
      out << l.name << ',' << l.surveyed->x() << ',' << l.surveyed->y() << ',' << l.surveyed->z() << '\n';
    return at("control.csv");
  }
  // The program's exit status; its output goes to `said`.
  int run(const std::string& arguments) {
    std::string command = std::string("\"") + LIO_SAM_PROGRAM + "\" " + arguments + " > \"" + at("said") + "\" 2>&1";
#ifdef _WIN32
    command = '"' + command + '"';  // cmd.exe takes the first and the last quote away
#endif
    const int status = std::system(command.c_str());
    std::stringstream text;
    text << std::ifstream(at("said")).rdbuf();
    said = text.str();
    return status;
  }
  std::string said;
};

TEST_F(LocalizeFiles, ASavedMapKeepsIt) {
  saveMap(recorded(), at("in"));
  const Map map = openMap(at("in"));
  const Map out = applyLocalization(map, planLocalization(map, targetsOf(map, 1.01), scaled()));
  saveMap(out, at("out"));
  const Map back = openMap(at("out"));
  expectLocalized(map, back, 1.01, 3e-3);
  ASSERT_TRUE(back.history.localized);
  EXPECT_EQ(back.history.localized->times, 1);
  EXPECT_NEAR(back.history.localized->scale, 1.01, 1e-9);
  EXPECT_NEAR(back.history.localized->turn, kTurn, 1e-9);
}

TEST_F(LocalizeFiles, TheCommandLineWritesANewMapAndSaysWhatItDid) {
  saveMap(recorded(), at("in"));
  const Map map = openMap(at("in"));
  const auto sizeBefore = fs::last_write_time(dir / "in" / "GlobalMap.pcd");
  const std::string csv = control(map, 1.0005);
  ASSERT_EQ(run("localize \"" + at("in") + "\" --out \"" + at("out") + "\" --control \"" + csv + "\" --scale yes"), 0) << said;
  EXPECT_NE(said.find("ppm"), std::string::npos) << said;
  EXPECT_NE(said.find("RMS"), std::string::npos) << said;
  EXPECT_EQ(fs::last_write_time(dir / "in" / "GlobalMap.pcd"), sizeBefore);
  const Map out = openMap(at("out"));
  expectLocalized(map, out, 1.0005, 3e-3);
  bool recorded = false;
  for (const auto& s : out.audit.steps())
    recorded = recorded || (s.step == "localize" && s.details.find("ppm") != std::string::npos);
  EXPECT_TRUE(recorded);
  // Not a second time, unless asked to
  EXPECT_NE(run("localize \"" + at("out") + "\" --out \"" + at("twice") + "\" --control \"" + csv + "\""), 0);
  EXPECT_NE(said.find("already"), std::string::npos) << said;
  EXPECT_FALSE(fs::exists(dir / "twice"));
  EXPECT_EQ(run("localize \"" + at("out") + "\" --out \"" + at("twice") + "\" --control \"" + csv + "\" --again yes"), 0) << said;
}

TEST_F(LocalizeFiles, TheCommandLineTakesTypedSourcesAndRefuses) {
  Map map = recorded();
  map.landmarks.clear();
  saveMap(map, at("in"));
  std::ofstream(at("source.csv")) << "name,x,y,z\nA,0,0,0\nB,60,8\n";
  std::ofstream(at("target.csv")) << "name,x,y,z\nA,1000,2000,10\nB,1008,1940\n";
  const std::string common = "localize \"" + at("in") + "\" --out \"" + at("out") + "\" --control \"" + at("target.csv") + "\"";
  EXPECT_NE(run(common), 0);  // nothing says where A and B are in the map
  EXPECT_NE(run(common + " --source \"" + at("source.csv") + "\" --scale yes"), 0);
  EXPECT_NE(said.find("at least 3"), std::string::npos) << said;
  ASSERT_EQ(run(common + " --source \"" + at("source.csv") + "\""), 0) << said;
  EXPECT_TRUE(openMap(at("out")).history.localized);
  EXPECT_EQ(run("localize --help"), 0);
  EXPECT_NE(said.find("--control"), std::string::npos) << said;
}
