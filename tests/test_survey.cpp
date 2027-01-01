// From a map to survey output: georeferencing, LAS, check points and the report.
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "coordinates.hpp"
#include "../src/platform.hpp"
#include "georeference.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "lio_sam_offline/las.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;
namespace fs = std::filesystem;

namespace {

constexpr std::int64_t kStart = 1573567236701553001;
const Vector3d kPost{2, 1, 0.5};  // seen by every keyframe
const Vector3d kAntenna{0.3, -0.2, 1.1};

template <class F>
std::string refusal(F&& f) {
  try {
    f();
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}

// A 200 m drive with a bend, near Boston, with one GPS fix a second. The map's own axes are turned by 2 rad.
struct Drive {
  Eigen::Isometry3d onEarth = Eigen::Translation3d(330123.4, 4690345.6, 30.7) * Eigen::AngleAxisd(2.0, Vector3d::UnitZ());
  Map map;
  std::vector<GnssFix> fixes;
  Drive() {
    std::vector<TrajectoryPoint> path;
    std::vector<Vector3d> antennas;
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    for (int i = 0; i < 200; ++i) {
      const std::int64_t ns = kStart + i * 1000000000LL;
      path.push_back({double(ns) * 1e-9, p.translation(), {0, 0, std::atan2(p(1, 0), p(0, 0))}, ns});
      antennas.push_back(onEarth * p * kAntenna);
      p = p * Eigen::Translation3d(1, 0, 0) * Eigen::AngleAxisd(i > 60 && i < 120 ? 0.03 : 0, Vector3d::UnitZ());
    }
    map = makeMap(path, {kPost}, {{0, 3, 0}, {5, 0, 1}});
    for (std::size_t i = 0; i < path.size(); ++i) {
      const Vector3d g = fromGrid({antennas[i]}, 32619)[0];
      GnssFix f;
      f.stampNs = path[i].timeNs, f.status = 0, f.latitude = g.x(), f.longitude = g.y(), f.altitude = g.z();
      fixes.push_back(f);
    }
  }
  double worst(const Map& m) const {
    double w = 0;
    for (std::size_t i = 0; i < map.trajectory.size(); ++i) {
      const Eigen::Isometry3d want = onEarth * map.trajectory[i].transform();
      w = std::max(w, (m.trajectory[i].position + *m.origin - want.translation()).norm());
      w = std::max(w, (m.trajectory[i].transform().linear() - want.linear()).norm());
    }
    return w;
  }
  void mark(int keyframe, bool check = false) {
    map.landmarks.push_back({"P" + std::to_string(keyframe),
                             {sightingOf(map, keyframe)},
                             Vector3d(onEarth * (map.trajectory[keyframe].transform() * kPost)),
                             true,
                             check});
  }
};

class Folder {
 public:
  Folder()
      : dir_(fs::temp_directory_path() /
             ("lio-sam-survey-" + std::to_string(lio_sam_offline::platform::processId()) + "-" + std::to_string(count_++))) {
    fs::create_directories(dir_);
  }
  ~Folder() { fs::remove_all(dir_); }
  std::string operator()(const char* name) const { return (dir_ / name).string(); }

 private:
  static inline int count_ = 0;
  fs::path dir_;
};
std::string contents(const std::string& path) {
  std::ostringstream out;
  out << std::ifstream(path, std::ios::binary).rdbuf();
  return out.str();
}
template <class T>
T at(const std::string& bytes, std::size_t offset) {
  T v;
  std::memcpy(&v, bytes.data() + offset, sizeof v);
  return v;
}

}  // namespace

TEST(Coordinates, ConvertsBothWays) {
  EXPECT_EQ(utmZone(42.35, -71.06), 32619);
  EXPECT_EQ(utmZone(-33.9, 151.2), 32756);
  EXPECT_EQ(utmZone(10, 180), 32601);
  const Vector3d g = toGrid({{42.36, -71.06, 12}}, 32619)[0];
  EXPECT_NEAR(g.x(), 330357.248, 0.001);  // from pyproj
  EXPECT_NEAR(g.y(), 4691803.150, 0.001);
  EXPECT_EQ(g.z(), 12);
  EXPECT_LT((fromGrid({g}, 32619)[0] - Vector3d(42.36, -71.06, 12)).norm(), 1e-8);
  EXPECT_EQ(crsName(32619), "WGS 84 / UTM zone 19N");
}
TEST(Coordinates, RefusesSystemsThatCannotWork) {
  EXPECT_NE(refusal([] { crsName(4326); }).find("no eastings"), std::string::npos);
  EXPECT_NE(refusal([] { crsName(2222); }).find("US survey feet"), std::string::npos);  // Arizona, in international feet
  EXPECT_NE(refusal([] { crsName(2065); }).find("mirrored"), std::string::npos);        // Krovak: south and west
  EXPECT_NE(refusal([] { crsName(999999); }).find("not a known"), std::string::npos);
  EXPECT_NE(refusal([] { toGrid({{42.36, -71.06, 0}}, 25832); }).find("not made for this place"), std::string::npos);
}

TEST(Coordinates, UsSurveyFeet) {
  EXPECT_EQ(crsName(2249), "NAD83 / Massachusetts Mainland (ftUS)");
  const Vector3d place(42.36, -71.06, 12);
  // The same grid in feet and in meters: positions here are meters for both.
  const Vector3d a = toGrid({place}, 2249)[0], b = toGrid({place}, 26986)[0];
  EXPECT_LT((a - b).norm(), 1e-3);
  EXPECT_LT((fromGrid({a}, 2249)[0] - place).norm(), 1e-8);
  EXPECT_EQ(unitOf(Units::System, 2249).meters, 1200.0 / 3937);
  EXPECT_EQ(unitOf(Units::Meters, 2249).meters, 1);
  EXPECT_EQ(unitOf(Units::System, 32619).meters, 1);
  EXPECT_EQ(unitOf(Units::UsSurveyFeet, 0).meters, 1200.0 / 3937);
  EXPECT_NE(crsWkt(2249).find("US survey foot"), std::string::npos);
  EXPECT_NE(crsWkt(2249).find("2249"), std::string::npos);
  for (const auto& [epsg, units, unit] : {std::tuple{32619, Units::UsSurveyFeet, "0.3048006096"},
                                          {2249, Units::Meters, "\"metre\",1"}}) {  // old spelling: PROJ's name
    const std::string wkt = crsWkt(epsg, units);
    EXPECT_NE(wkt.find(unit), std::string::npos) << wkt;
    EXPECT_EQ(wkt.find("\"" + std::to_string(epsg) + "\""), std::string::npos) << wkt;  // no longer that system
  }
}
TEST(Coordinates, ListsEverySystemThatWorks) {
  const auto& all = coordinateSystems();
  EXPECT_GT(all.size(), 4900u);
  EXPECT_GT(std::count_if(all.begin(), all.end(), [](const auto& s) { return s.feet; }), 700);
  const auto at = [&](int epsg) { return std::find_if(all.begin(), all.end(), [&](const auto& s) { return s.epsg == epsg; }); };
  ASSERT_TRUE(at(2249) != all.end() && at(26986) != all.end() && at(32619) != all.end());
  EXPECT_TRUE(at(2249)->feet && !at(26986)->feet && at(2249)->covers(42.36, -71.06) && !at(2249)->covers(48, 11));
  EXPECT_TRUE(at(2222) == all.end() && at(2065) == all.end() && at(4326) == all.end());
  // All of them, a few at a time to stay quick: each can really be used.
  for (std::size_t i = 0; i < all.size(); i += 97) EXPECT_EQ(refusal([&] { crsWkt(all[i].epsg); }), "") << all[i].epsg;
}

TEST(Georeference, WorksInFeet) {
  const Drive d;
  const auto feet = georeference(d.map, d.fixes, 2249, kAntenna), meters = georeference(d.map, d.fixes, 26986, kAntenna);
  EXPECT_NEAR(feet.fit.horizontalMedian, meters.fit.horizontalMedian, 1e-3);  // both in meters
  for (std::size_t k : {0, 199})
    EXPECT_LT(
        (feet.map.trajectory[k].position + *feet.map.origin - meters.map.trajectory[k].position - *meters.map.origin).norm(),
        0.002);
  const Folder dir;
  exportTrajectory(feet.map, dir("ft.csv"));
  exportTrajectory(meters.map, dir("m.csv"));
  const auto firstX = [&](const char* name) {
    const std::string text = contents(dir(name));
    const auto line = text.find('\n') + 1;
    return std::stod(text.substr(text.find(',', line) + 1));
  };
  EXPECT_NEAR(firstX("ft.csv") * 1200 / 3937, firstX("m.csv"), 0.002);
  exportMap(feet.map, dir("ft.las"));
  exportMap(meters.map, dir("m.las"));
  const std::string a = contents(dir("ft.las")), b = contents(dir("m.las"));
  for (int k = 0; k < 6; ++k) EXPECT_NEAR(at<double>(a, 179 + 8 * k) * 1200 / 3937, at<double>(b, 179 + 8 * k), 0.003) << k;
}
TEST(Units, ConvertAnyMapBothWays) {
  Drive d;
  const Folder dir;
  // Without a coordinate system.
  d.map.units = Units::UsSurveyFeet;
  EXPECT_NEAR(elevationsOf(d.map).high, 3.281, 1e-9);
  EXPECT_EQ(clip(d.map, {ElevationRange{3, 4}, {}}).cloud->size(), 200u);
  exportMap(d.map, dir("ft.ply"));
  EXPECT_NEAR(openMap(dir("ft.ply")).cloud->points[150].x, d.map.cloud->points[150].x * 3937 / 1200, 1e-3);
  // Without control points, the system given decides the unit. The export of a map saved in the other unit converts.
  Map m = georeference(d.map, d.fixes, 32619, kAntenna).map;
  EXPECT_EQ(m.units, Units::Meters);
  m.units = Units::UsSurveyFeet;
  EXPECT_NEAR(shiftOf(m)->x() * 1200 / 3937, m.origin->x(), 1e-6);
  saveMap(m, dir("map"));
  const Map again = openMap(dir("map"));
  EXPECT_EQ(again.units, Units::UsSurveyFeet);
  EXPECT_LT((*again.origin - *m.origin).norm(), 1e-3);
  EXPECT_NEAR(again.cloud->points[7].x, m.cloud->points[7].x, 1e-4);  // map folders stay in meters
  exportMap(m, dir("ft.las"));
  m.units = Units::Meters;
  exportMap(m, dir("m.las"));
  EXPECT_NEAR(at<double>(contents(dir("ft.las")), 179) * 1200 / 3937, at<double>(contents(dir("m.las")), 179), 0.002);
  EXPECT_NE(contents(dir("ft.las")).find("US survey foot"), std::string::npos);
  EXPECT_THROW(unitsFrom("feet"), std::runtime_error);
}
TEST(Units, ControlPointsInFeet) {
  Drive d;
  const Folder dir;
  std::ofstream csv(dir("control.csv"));
  std::vector<Landmark> want;
  for (int k : {5, 60, 110, 195}) {
    const Vector3d utm = d.onEarth * (d.map.trajectory[k].transform() * kPost);
    const Vector3d g = toGrid(fromGrid({utm}, 32619), 2249)[0] * 3937 / 1200;
    d.map.landmarks.push_back({"P" + std::to_string(k), {sightingOf(d.map, k)}, {}});
    csv << std::fixed << "P" << k << "," << g.x() << "," << g.y() << "," << g.z() << "\n";
  }
  csv.close();
  importControl(d.map, dir("control.csv"), 2249);
  EXPECT_EQ(d.map.epsg, 2249);
  EXPECT_FALSE(d.map.origin);
  saveMap(d.map, dir("before"));  // not adjusted yet: the system is kept
  const Map opened = openMap(dir("before"));
  EXPECT_EQ(opened.epsg, 2249);
  EXPECT_FALSE(opened.origin);
  const auto a = adjust(opened);
  for (const auto& e : a.errors) EXPECT_LT(e.after, 0.02) << e.name;
  EXPECT_EQ(a.map.epsg, 2249);
  EXPECT_LT((a.map.trajectory[100].position + *a.map.origin -
             toGrid(fromGrid({d.onEarth * d.map.trajectory[100].position}, 32619), 2249)[0])
                .norm(),
            0.1);
  writeLandmarks(a.map, dir("out.csv"), kUsSurveyFoot);
  const auto back = readLandmarks(dir("out.csv"), kUsSurveyFoot);
  EXPECT_LT((*back[0].surveyed - *a.map.landmarks[0].surveyed).norm(), 1e-3);
  EXPECT_LT((back[0].seen[0].local - a.map.landmarks[0].seen[0].local).norm(), 1e-3);
  Map other = a.map;
  EXPECT_NE(refusal([&] { importControl(other, dir("control.csv"), 32619); }).find("Massachusetts"), std::string::npos);
}

TEST(Georeference, PutsTheMapInItsPlace) {
  const Drive d;
  const auto r = georeference(d.map, d.fixes, 0, kAntenna);
  EXPECT_EQ(r.map.epsg, 32619);
  EXPECT_LT(d.worst(r.map), 0.002);
  EXPECT_LT(r.fit.horizontalMax, 0.002);
  EXPECT_EQ(r.fit.used, 200u);
  // The points moved along, and the input did not.
  const Vector3d want = d.onEarth * (*d.map.cloud)[150].getVector3fMap().cast<double>();
  EXPECT_LT(((*r.map.cloud)[150].getVector3fMap().cast<double>() + *r.map.origin - want).norm(), 0.002);
  EXPECT_FALSE(d.map.origin);
  // Doing it again changes nothing.
  EXPECT_LT(d.worst(georeference(r.map, d.fixes, 0, kAntenna).map), 0.002);
}
TEST(Georeference, IgnoresBadFixes) {
  Drive d;
  for (int i = 20; i < 70; ++i) d.fixes[i].latitude += 0.0005, d.fixes[i].altitude += 80;  // a quarter, 55 m off
  d.fixes[5].status = -1;
  d.fixes[6].latitude = d.fixes[6].longitude = 0;
  d.fixes[7].latitude = NAN;
  const auto r = georeference(d.map, d.fixes, 0, kAntenna);
  EXPECT_LT(d.worst(r.map), 0.02);
  EXPECT_LE(r.fit.used, 152u);
  EXPECT_GT(r.fit.horizontalMax, 50);  // but does not hide them
}
TEST(Georeference, SaysWhyItCannot) {
  Drive d;
  EXPECT_NE(refusal([&] { georeference(d.map, {}); }).find("no GPS fixes"), std::string::npos);
  auto late = d.fixes;
  for (auto& f : late) f.stampNs += 1000000000000;
  EXPECT_NE(refusal([&] { georeference(d.map, late); }).find("same time"), std::string::npos);
  Drive still;
  for (auto& p : still.map.trajectory) p.position *= 0.001;
  for (auto& f : still.fixes) f.latitude = d.fixes[0].latitude, f.longitude = d.fixes[0].longitude;
  EXPECT_NE(refusal([&] { georeference(still.map, still.fixes); }).find("too short"), std::string::npos);
  d.map.origin = Vector3d(1, 2, 3);  // from control points
  EXPECT_NE(refusal([&] { georeference(d.map, d.fixes); }).find("control points"), std::string::npos);
}
TEST(Georeference, AdjustRefusesControlFromAnotherSystem) {
  Drive d;
  for (int k : {10, 100, 190}) d.mark(k);
  Map m = georeference(d.map, d.fixes, 0, kAntenna).map;
  const auto a = adjust(m);
  EXPECT_LT(d.worst(a.map), 0.01);
  EXPECT_EQ(a.map.epsg, 32619);
  for (auto& l : m.landmarks) l.surveyed->x() += 200000;
  EXPECT_NE(refusal([&] { adjust(m); }).find("another system"), std::string::npos);
}

TEST(Las, HoldsFullCoordinatesTimeAndSystem) {
  const Drive d;
  const Folder dir;
  const Map m = georeference(d.map, d.fixes, 0, kAntenna).map;
  exportMap(m, dir("map.LAS"));
  const std::string las = contents(dir("map.LAS"));
  ASSERT_GT(las.size(), 375u);
  EXPECT_EQ(las.substr(0, 4), "LASF");
  EXPECT_EQ(las[24] * 10 + las[25], 14);
  const auto start = at<std::uint32_t>(las, 96);
  EXPECT_EQ(at<std::uint64_t>(las, 247), m.cloud->size());
  EXPECT_EQ(las.size(), start + 30 * m.cloud->size());
  EXPECT_NE(las.substr(375, start - 375).find("UTM zone 19N"), std::string::npos);
  Vector3d low = Vector3d::Constant(1e12), high = -low;
  for (std::size_t i = 0; i < m.cloud->size(); ++i) {
    Vector3d p;
    for (int k = 0; k < 3; ++k)
      p[k] = at<std::int32_t>(las, start + 30 * i + 4 * k) * at<double>(las, 131 + 8 * k) + at<double>(las, 155 + 8 * k);
    ASSERT_LT((p - *m.origin - (*m.cloud)[i].getVector3fMap().cast<double>()).cwiseAbs().maxCoeff(), 0.00051);
    low = low.cwiseMin(p), high = high.cwiseMax(p);
  }
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(at<double>(las, 179 + 16 * k), high[k], 1e-6);
    EXPECT_NEAR(at<double>(las, 187 + 16 * k), low[k], 1e-6);
  }
  // Point 203 is the second keyframe's second surface point: 200 corners, then two surfaces each.
  EXPECT_NEAR(at<double>(las, start + 30 * 203 + 22), 1573567237.701553 - 315964800 + 18 - 1e9, 1e-5);
}
TEST(Las, WorksWithoutASystemAndRefusesOtherNames) {
  const Drive d;
  const Folder dir;
  exportMap(d.map, dir("local.las"));
  EXPECT_EQ(at<std::uint32_t>(contents(dir("local.las")), 96), 375u);
  EXPECT_NE(refusal([&] { exportMap(d.map, dir("map.xyz")); }).find(".las"), std::string::npos);
}

TEST(Clip, KeepsOrLeavesOutElevations) {
  // Each keyframe adds a post (corner) at 0.5 m and surfaces at 0 and 1 m.
  Drive d;
  const auto left = [&](const ElevationFilter& f) { return clip(d.map, f).cloud->size(); };
  EXPECT_EQ(left({}), 600u);
  EXPECT_EQ(left({ElevationRange{0.5, 1}, {}}), 400u);  // the ends belong to it
  EXPECT_EQ(left({{}, ElevationRange{0.4, 0.6}}), 400u);
  EXPECT_EQ(left({ElevationRange{0.4, 5}, ElevationRange{0.9, 2}}), 200u);
  ElevationRange open;
  open.low = 0.6;
  EXPECT_EQ(left({open, {}}), 200u);
  EXPECT_EQ(pointsLeft(d.map, {open, {}}), 200u);
  EXPECT_EQ(d.map.cloud->size(), 600u);  // the map itself is not changed
  // Elevations are the real ones.
  d.map.origin = Vector3d(330000, 4690000, 30.7);
  EXPECT_NEAR(elevationsOf(d.map).low, 30.7, 1e-9);
  EXPECT_NEAR(elevationsOf(d.map).high, 31.7, 1e-9);
  EXPECT_EQ(left({ElevationRange{31.2, 31.7}, {}}), 400u);  // despite rounding
  EXPECT_NE(refusal([&] { left({ElevationRange{0, 1}, {}}); }).find("30.70 to 31.70"), std::string::npos);
  EXPECT_NE(refusal([&] { left({ElevationRange{2, 1}, {}}); }).find("above"), std::string::npos);
  d.map.sizes.clear(), d.map.trajectory.clear();  // opened from a single file
  EXPECT_EQ(left({ElevationRange{31.2, 31.7}, {}}), 400u);
}
TEST(Clip, PointsKeepTheirTimeInLas) {
  const Drive d;
  const Folder dir;
  exportMap(d.map, dir("all.las"));
  exportMap(clip(d.map, {ElevationRange{0.9, 1.1}, {}}), dir("top.las"));
  const std::string all = contents(dir("all.las")), top = contents(dir("top.las"));
  const auto a = at<std::uint32_t>(all, 96), t = at<std::uint32_t>(top, 96);
  ASSERT_EQ(at<std::uint64_t>(top, 247), 200u);
  EXPECT_NEAR(at<double>(top, 187 + 32), 1, 1e-9);  // lowest z in the header
  for (std::size_t k = 0; k < 200; ++k) {           // the second surface point of each keyframe
    const double time = at<double>(top, t + 30 * k + 22);
    ASSERT_GT(time, 0);
    ASSERT_EQ(time, at<double>(all, a + 30 * (200 + 2 * k + 1) + 22)) << k;
  }
}

TEST(Survey, FixingAMistakeAfterSavingLeavesNoTrace) {
  Drive d;
  for (int k : {5, 60, 110, 150, 195}) d.mark(k);
  const Adjustment clean = adjust(d.map);
  Map wrong = d.map;
  wrong.landmarks[2].surveyed->x() += 3;
  const Folder dir;
  saveMap(adjust(wrong).map, dir("saved"));
  Map again = openMap(dir("saved"));
  EXPECT_EQ(again.unadjusted.size(), again.trajectory.size());
  EXPECT_GT(d.worst(again), 0.5);
  again.landmarks[2].surveyed = d.map.landmarks[2].surveyed;
  const Map fixed = adjust(again).map;
  for (std::size_t k = 0; k < fixed.trajectory.size(); ++k)
    ASSERT_LT((fixed.trajectory[k].position + *fixed.origin - clean.map.trajectory[k].position - *clean.map.origin).norm(), 0.005)
        << k;
  // The points follow the path: this post is point 110.
  EXPECT_LT((positionOf(fixed, fixed.landmarks[2].seen[0]) - (*fixed.cloud)[110].getVector3fMap().cast<double>()).norm(), 0.005);
}
TEST(Survey, CheckPointsDoNotSteerTheMap) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  const Map without = adjust(d.map).map;
  d.mark(110, true);
  d.map.landmarks.back().surveyed->x() += 0.4;
  const Map with = adjust(d.map).map;
  EXPECT_EQ(with.trajectory[110].position, without.trajectory[110].position);
  EXPECT_NEAR(surveyOffset(with, with.landmarks.back())->x(), -0.4, 0.01);
  const Accuracy check = accuracy(with, true), control = accuracy(with, false);
  EXPECT_EQ(check.points, 1u);
  EXPECT_NEAR(check.horizontal, 0.4, 0.01);
  EXPECT_EQ(control.points, 4u);
  EXPECT_LT(control.horizontal, 0.01);
}
TEST(Survey, KeepsCheckAndSystemInFiles) {
  Drive d;
  for (int k : {5, 60, 150}) d.mark(k, k == 60);
  const Folder dir;
  saveMap(georeference(d.map, d.fixes, 0, kAntenna).map, dir("m"));
  const Map m = openMap(dir("m"));
  EXPECT_EQ(m.epsg, 32619);
  ASSERT_EQ(m.landmarks.size(), 3u);
  EXPECT_TRUE(m.landmarks[1].check && !m.landmarks[0].check && !m.landmarks[2].check);
  exportTrajectory(m, dir("t.csv"));
  EXPECT_EQ(contents(dir("t.csv")).find("time,x,y,z,roll,pitch,yaw,latitude,longitude\n"), 0u);
  std::ofstream(dir("c.csv")) << "A,1,2,3,check\nB,1,2,,control\nC,1,2,3\n";
  const auto read = readLandmarks(dir("c.csv"));
  EXPECT_TRUE(read[0].check && !read[1].check && !read[1].hasHeight && !read[2].check);
  std::ofstream(dir("bad.csv")) << "A,1,2,3,maybe\n";
  EXPECT_THROW(readLandmarks(dir("bad.csv")), std::runtime_error);
  // From before check points existed.
  std::ofstream(dir("old.csv"))
      << "name,x,y,z,survey_x,survey_y,survey_z,error,keyframe,local_x,local_y,local_z\nA,1,2,3,4,5,6,7,8,1,2,3\n";
  EXPECT_EQ(readLandmarks(dir("old.csv")).at(0).seen.at(0).keyframe, 8u);
}
TEST(Survey, LandmarksFollowToANewRun) {
  Drive d;
  for (int k : {6, 61, 151}) d.mark(k);
  // The same drive with every third keyframe, in a map that points elsewhere.
  const Eigen::Isometry3d turned = Eigen::Translation3d(5, 6, 7) * Eigen::AngleAxisd(-1, Vector3d::UnitZ());
  std::vector<TrajectoryPoint> path;
  for (std::size_t k = 0; k < 150; k += 3) {
    auto p = d.map.trajectory[k];
    p.position = turned * p.position, p.rollPitchYaw.z() -= 1;
    path.push_back(p);
  }
  const Map next = makeMap(path, {kPost}, {{0, 3, 0}});
  const auto carried = carryLandmarks(d.map, next);
  ASSERT_EQ(carried.size(), 3u);
  for (int i : {0, 1}) {
    ASSERT_EQ(carried[i].seen.size(), 1u);
    EXPECT_LT((positionOf(next, carried[i].seen[0]) - turned * positionOf(d.map, d.map.landmarks[i].seen[0])).norm(), 0.1) << i;
  }
  EXPECT_EQ(carried[0].seen[0].keyframe, 2u);
  EXPECT_TRUE(carried[2].seen.empty() && carried[2].surveyed);  // the new run ended earlier
  Map other = next;
  for (auto& p : other.trajectory) p.time += 5000;
  EXPECT_TRUE(carryLandmarks(d.map, other).empty());
}

TEST(Report, StatesErrorsAndIsSafeHtml) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  d.mark(110, true);
  d.map.landmarks.back().surveyed->x() += 0.4;
  d.map.landmarks.push_back({"far", {}, Vector3d(1, 2, 3)});
  Map m = adjust(d.map).map;
  m.epsg = 32619;
  ReportDetails info;
  info.project = "Dock <A> & \"B\"";
  info.gps = compareWithGps(m, d.fixes, kAntenna);
  EXPECT_FALSE(info.gps->fitted);
  EXPECT_LT(info.gps->horizontalMax, 0.05);
  const std::string html = surveyReport(m, info);
  const auto has = [&](const char* text) { return html.find(text) != std::string::npos; };
  EXPECT_TRUE(has("Dock &lt;A&gt; &amp; &quot;B&quot;") && !has("<A>"));
  EXPECT_TRUE(has("WGS 84 / UTM zone 19N (EPSG:32619)"));
  EXPECT_TRUE(has("2019-11-12 14:00:36 UTC (1573567236.701553001 s)"));
  EXPECT_TRUE(has("Control points</h2>") && has("Check points</h2>") && has("-0.40"));
  EXPECT_TRUE(has("not placed in the map, so not used: far"));
  EXPECT_TRUE(has("at least 20 check points and ASPRS for 30"));
  EXPECT_TRUE(has("using ONLY 1 checkpoint.") && has("RMSE<sub>3D</sub>") && !has("tested to meet"));
  EXPECT_TRUE(!has("nan") && !has("inf"));
}
TEST(Report, StatesTheAsprsAccuracyOfEnoughCheckPoints) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  Map m = adjust(d.map).map;
  m.epsg = 32619;
  for (int i = 0; i < 30; ++i) {  // each 3 cm off in one direction or the other, and all 2 cm too low
    Landmark l{"C" + std::to_string(i), {sightingOf(m, std::size_t(10 + 6 * i))}, {}};
    l.surveyed = positionOf(m, l.seen[0]) + *m.origin + Vector3d(i % 2 ? 0.03 : -0.03, 0, 0.02);
    l.check = true;
    m.landmarks.push_back(l);
  }
  const Accuracy a = accuracy(m, true);
  EXPECT_NEAR(a.mean.x(), 0, 1e-5);
  EXPECT_NEAR(a.mean.z(), -0.02, 1e-5);
  ReportDetails info;
  info.surveyHorizontal = 0.04;
  const std::string html = surveyReport(m, info);
  const auto has = [](const std::string& in, const char* text) { return in.find(text) != std::string::npos; };
  // The survey's own 4 cm make 3 cm into 5.
  EXPECT_TRUE(has(html, "Edition 2, Version 2 (2024) for a 5 cm RMSE<sub>H</sub> Horizontal Positional Accuracy Class"));
  EXPECT_TRUE(has(html, "RMSE<sub>H</sub> = 5.0 cm.") && has(html, "RMSE<sub>V</sub> = 2.0 cm."));
  EXPECT_TRUE(has(html, "RMSE<sub>3D</sub> = 5.4 cm.") && has(html, "for a 6 cm RMSE<sub>3D</sub>"));
  EXPECT_FALSE(has(html, "ONLY") || has(html, "treat the figures"));
  EXPECT_TRUE(has(html, "off in the same direction") && has(html, "ΔH -0.020"));
  // The same words in feet, as the standard speaks of centimeters.
  m.units = Units::UsSurveyFeet;
  EXPECT_TRUE(has(surveyReport(m, info), "RMSE<sub>H</sub> = 0.164 US ft."));  // the class stays in cm
  // One point far off is a mistake to be found first, in the map or in the survey.
  Map wrong = m;
  wrong.landmarks[7].surveyed->y() += 1;
  EXPECT_TRUE(has(surveyReport(wrong, info), "more than three times") && has(surveyReport(wrong, info), "C7"));
  EXPECT_FALSE(has(surveyReport(wrong, info), "tested to meet"));
  EXPECT_FALSE(has(surveyReport(m, info), "more than three times"));
  m.landmarks.back().used = true;  // not independent any more
  EXPECT_FALSE(has(surveyReport(m, info), "tested to meet"));
}
TEST(Report, StatesTheMisclosureAndKeepsItWithTheMap) {
  Drive d;
  EXPECT_NE(surveyReport(d.map, {}).find("Not measured."), std::string::npos);
  auto& c = d.map.misclosure;
  c.how = Misclosure::WeakMatch, c.error = {0.3, 0.4, -0.1}, c.corrected = {0.3, 0.4, 0}, c.length = 1000;
  d.map.loops = {{20, 3}, {21, 4}};
  const Folder dir;
  saveMap(georeference(d.map, d.fixes, 0, kAntenna).map, dir("m"));
  Map m = openMap(dir("m"));
  EXPECT_EQ(m.misclosure.how, Misclosure::WeakMatch);
  EXPECT_EQ(m.misclosure.error, c.error);
  EXPECT_EQ(m.misclosure.corrected, c.corrected);
  EXPECT_EQ(m.misclosure.length, 1000);
  EXPECT_TRUE(m.loops.size() == 2 && m.loops[1].now == 21 && m.loops[1].before == 4);
  m.units = Units::Meters;
  const std::string html = surveyReport(m, {});
  const auto has = [](const std::string& in, const char* text) { return in.find(text) != std::string::npos; };
  EXPECT_TRUE(has(html, "<td>Measured</td><td>0.500</td><td>0.100</td><td>0.510</td><td>1:1961</td>"));
  EXPECT_TRUE(has(html, "<td>Left</td><td>0.000</td><td>0.100</td><td>0.100</td><td>1:10000</td>"));
  EXPECT_TRUE(has(html, "weak match"));
  m.units = Units::UsSurveyFeet;
  EXPECT_TRUE(has(surveyReport(m, {}), "<td>Measured</td><td>1.640</td>"));
}
TEST(Report, ListsTheLandmarksUsedAndTheirErrors) {
  Drive d;
  for (int k : {5, 60, 195}) d.mark(k);
  d.mark(110, true);
  d.map.landmarks[1].surveyed->x() += 0.3;                                                 // so there is something to correct
  d.map.landmarks.push_back({"tie", {sightingOf(d.map, 20), sightingOf(d.map, 40)}, {}});  // wrong, but only to be seen
  d.map.landmarks.push_back({"alone", {sightingOf(d.map, 30)}, {}});
  Map m = adjust(d.map).map;
  std::vector<bool> used;
  for (const auto& l : m.landmarks) used.push_back(l.used);
  EXPECT_EQ(used, (std::vector<bool>{true, true, true, false, true, false}));
  const Folder dir;
  saveMap(m, dir("map"));
  for (std::size_t i = 0; i < used.size(); ++i) EXPECT_EQ(openMap(dir("map")).landmarks[i].used, used[i]) << i;

  const auto section = [](const std::string& html) {
    const auto from = html.find("Landmarks used to place");
    return html.substr(from, html.find("<h2>", from) - from);
  };
  const std::string meters = surveyReport(m, {}), list = section(meters);
  for (const char* in : {"P5<", "P60<", "P195<", "tie<", "Seen 2 times, not surveyed", "Errors in meters"})
    EXPECT_NE(list.find(in), std::string::npos) << in;
  for (const char* out : {"P110", "alone"}) EXPECT_EQ(list.find(out), std::string::npos) << out;
  EXPECT_NE(meters.find("3 control points"), std::string::npos);

  // In feet, every error is larger by the same factor.
  Map feet = m;
  feet.units = Units::UsSurveyFeet;
  const Accuracy a = accuracy(m, true);
  const std::string html = surveyReport(feet, {});
  char want[60];
  std::snprintf(want, sizeof want, "%.3f US ft horizontal", 2.4477 * 0.5 * (a.x + a.y) * 3937 / 1200);
  EXPECT_NE(html.find(want), std::string::npos) << want;
  EXPECT_NE(section(html).find("Errors in US survey feet"), std::string::npos);
  EXPECT_NE(html.find("1200/3937"), std::string::npos);
  EXPECT_EQ(html.find(" m "), std::string::npos) << html.substr(html.find(" m ") - 60, 120);

  // Says so when a point's part has changed since.
  m.landmarks[0].check = true;
  m.landmarks[3].check = false;
  const std::string changed = surveyReport(m, {});
  EXPECT_NE(changed.find("Not independent: Adjust used P5"), std::string::npos);
  EXPECT_NE(changed.find("has not been adjusted to: P110"), std::string::npos);
  const std::string gps = surveyReport(georeference(d.map, d.fixes, 0, kAntenna).map, {});
  EXPECT_NE(gps.find("GPS placed the map"), std::string::npos);
}
TEST(Report, FollowsNssdaWhereTheAxesDiffer) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  const Map adjusted = adjust(d.map).map;
  const auto with = [&](double east, double north) {
    Map m = adjusted;
    for (int i = 0; i < 20; ++i) {
      Landmark l{"C" + std::to_string(i), {sightingOf(m, std::size_t(10 + 6 * i))}, {}};
      l.surveyed = positionOf(m, l.seen[0]) + *m.origin + Vector3d(i % 2 ? east : -east, i % 4 < 2 ? north : -north, 0);
      l.check = true;
      m.landmarks.push_back(l);
    }
    return surveyReport(m, {});
  };
  const auto has = [](const std::string& in, const char* text) { return in.find(text) != std::string::npos; };
  EXPECT_TRUE(has(with(0.1, 0.1), "0.245 m horizontal"));   // 1.7308 times the 0.1414 of both
  EXPECT_TRUE(has(with(0.1, 0.07), "0.208 m horizontal"));  // 2.4477 times the mean of the two
  const std::string uneven = with(0.1, 0.01);               // for which NSSDA has no factor: at most 1.96 times 0.1005
  EXPECT_TRUE(has(uneven, "0.197 m horizontal") && has(uneven, "less than 0.6"));
  EXPECT_FALSE(has(with(0.1, 0.07), "less than 0.6"));
}
TEST(Report, ExplainsTheAdjustmentAndTestsIt) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  d.map.landmarks[1].horizontal = false;
  const Map m = adjust(d.map).map;
  const std::string html = surveyReport(m, {});
  const auto has = [&](const char* text) { return html.find(text) != std::string::npos; };
  EXPECT_TRUE(has("<h2>Method of adjustment</h2>") && has("0.050 meters") && has("0.010 meters"));
  EXPECT_TRUE(has("3 horizontally and 4 in height"));
  EXPECT_TRUE(has("Variance factor") && has("Redundancy"));
  EXPECT_FALSE(has("nan"));
  // Not of a map that was never adjusted.
  EXPECT_EQ(surveyReport(d.map, {}).find("Method of adjustment"), std::string::npos);
}
TEST(Report, ShowsHowThePathShifted) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  *d.map.landmarks[1].surveyed += Vector3d(0.3, 0.2, 0.4);  // so that the path has to bend
  const auto section = [](const std::string& html) {
    const auto from = html.find("<h2>Path shift</h2>");
    return from == std::string::npos ? std::string() : html.substr(from, html.find("<h2>", from + 5) - from);
  };
  const auto count = [](const std::string& in, const std::string& what) {
    std::size_t n = 0;
    for (auto at = in.find(what); at != std::string::npos; at = in.find(what, at + 1)) ++n;
    return n;
  };
  EXPECT_TRUE(section(surveyReport(d.map, {})).empty());  // never adjusted
  Map m = adjust(d.map).map;
  const std::string html = section(surveyReport(m, {}));
  EXPECT_EQ(count(html, "<line class=shift "), 2 * m.trajectory.size());  // one at each keyframe, in both pictures
  double most = 0;
  for (std::size_t k = 0; k < m.trajectory.size(); ++k)
    most = std::max(most, (m.trajectory[k].position - m.unadjusted[k].position).norm());
  char want[40];
  std::snprintf(want, sizeof want, "<td>%.3f</td>", most);
  EXPECT_NE(html.find(want), std::string::npos) << want;
  EXPECT_NE(html.find("times larger than true"), std::string::npos);
  EXPECT_EQ(html.find("nan"), std::string::npos);
  // In feet the figures change, and the pictures stay.
  Map feet = m;
  feet.units = Units::UsSurveyFeet;
  const std::string other = section(surveyReport(feet, {}));
  std::snprintf(want, sizeof want, "<td>%.3f</td>", most * 3937 / 1200);
  EXPECT_NE(other.find(want), std::string::npos) << want;
  EXPECT_EQ(other.find(" m "), std::string::npos);
  // A long path does not make a report of many megabytes.
  while (m.trajectory.size() < 20000)
    for (auto* path : {&m.trajectory, &m.unadjusted}) path->insert(path->end(), path->begin(), path->begin() + 200);
  m.accuracy.clear();
  EXPECT_LT(section(surveyReport(m, {})).size(), 400000u);
  // Nor is there a picture of nothing.
  m.unadjusted = m.trajectory;
  EXPECT_EQ(count(section(surveyReport(m, {})), "<line"), 0u);
}
TEST(Report, SaysHowThePointsWereRebuilt) {
  Drive d;
  const auto points = [&] {
    const std::string html = surveyReport(d.map, {});
    const auto from = html.find("<th>Points from</th><td>");
    return from == std::string::npos ? std::string() : html.substr(from + 24, html.find("</td>", from) - from - 24);
  };
  d.map.units = Units::Meters;
  EXPECT_EQ(points(), "");  // from the run, or rebuilt by a version that did not record it
  d.map.rebuilt = RebuildRecord{0.05, true, 3536, 0};
  EXPECT_EQ(points(),
            "The recording, read again and placed along the path: 3536 scans. Thinned to one measured point in each cube with "
            "sides of 0.050 m, the one measured from closest by");
  d.map.units = Units::UsSurveyFeet;
  EXPECT_NE(points().find("sides of 0.164 US ft,"), std::string::npos) << points();
  d.map.rebuilt = RebuildRecord{0, false, 400, 3};
  EXPECT_EQ(
      points(),
      "The recording, read again and placed along the path: 400 scans, keyframes only; 3 more could not be read. Not thinned");
}
TEST(Report, DoesNotClaimAccuracyItCannotKnow) {
  Drive d;
  EXPECT_NE(surveyReport(d.map, {}).find("accuracy cannot be stated"), std::string::npos);
  d.mark(5), d.mark(150);
  const std::string html = surveyReport(adjust(d.map).map, {});
  EXPECT_NE(html.find("No independent check points"), std::string::npos);
  EXPECT_EQ(html.find("NSSDA"), std::string::npos);
  EXPECT_NE(html.find("its name was not given"), std::string::npos);
}
TEST(Report, HeightsAloneFromControlOnAMapPlacedByGps) {
  Drive d;
  for (int k : {5, 60, 150, 195}) d.mark(k);
  for (auto& l : d.map.landmarks) setCorrections(l, false, true);
  const Map m = adjust(georeference(d.map, d.fixes, 0, kAntenna).map).map;
  const Folder dir;
  saveMap(m, dir("m"));
  const Map again = openMap(dir("m"));
  ASSERT_EQ(again.history.leveledBy.size(), 4u);
  EXPECT_TRUE(again.history.placedBy.empty() && again.history.leveledBy[0].hasHeight);
  EXPECT_FALSE(correctsHorizontal(again.landmarks[0]));
  const std::string html = surveyReport(again, {});
  EXPECT_NE(html.find("GPS in the recording; heights from 4 control points"), std::string::npos);
  EXPECT_NE(html.find("Those of the control points"), std::string::npos);
  // A map saved before the American spelling still says where its heights came from.
  std::ifstream in(dir("m") + "/history.csv");
  std::string text{std::istreambuf_iterator<char>(in), {}};
  for (std::size_t at; (at = text.find("leveled_by")) != std::string::npos;) text.replace(at, 10, "levelled_by");  // old spelling
  std::ofstream(dir("m") + "/history.csv") << text;
  EXPECT_EQ(openMap(dir("m")).history.leveledBy.size(), 4u);
  // Placing it with x and y too replaces that.
  Map both = again;
  for (auto& l : both.landmarks) setCorrections(l, true, true);
  const auto h = adjust(both).map.history;
  EXPECT_TRUE(h.leveledBy.empty() && h.placedBy.size() == 4);
}
TEST(Rebuilt, RemembersThatThePathWasBent) {
  Drive d;
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  EXPECT_FALSE(moveStretch(d.map, {0, 199}, {{0, 0, 1}, {0, 0, 0}}, 0).rebuilt->pathChanged);  // moved whole
  EXPECT_FALSE(deleteStretch(d.map, {10, 20}).rebuilt->pathChanged);
  const Map bent = moveStretch(d.map, {50, 60}, {{0, 0, 1}, {0, 0, 0}}, 0);
  EXPECT_TRUE(bent.rebuilt->pathChanged);
  for (int k : {5, 60, 150, 195}) d.mark(k);
  *d.map.landmarks[1].surveyed += Vector3d(0.3, 0.2, 0.4);
  EXPECT_TRUE(adjust(d.map).map.rebuilt->pathChanged);
  const Folder f;
  saveMap(bent, f("bent"));
  EXPECT_TRUE(openMap(f("bent")).rebuilt->pathChanged);
}
TEST(Rebuilt, RemembersWhatWasMarkedBefore) {
  Drive d;
  d.mark(5, true), d.mark(60, true);
  d.map.landmarks[0].seen[0].beforeRebuild = true;
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  const Folder f;
  saveMap(d.map, f("m"));
  const Map m = openMap(f("m"));
  EXPECT_TRUE(m.landmarks[0].seen[0].beforeRebuild);
  EXPECT_FALSE(m.landmarks[1].seen[0].beforeRebuild);
  EXPECT_TRUE(carryLandmarks(d.map, m)[1].seen[0].beforeRebuild);
  // As an earlier version wrote it: the record without its last cell.
  std::string history = contents(f("m") + "/history.csv");
  const auto row = history.find("rebuilt,"), end = history.find('\n', row);
  history.replace(row, end - row, "rebuilt,all,0.05,200,0");
  std::ofstream(f("m") + "/history.csv", std::ios::binary) << history;
  const Map old = openMap(f("m"));
  for (const auto& l : old.landmarks) EXPECT_TRUE(l.seen[0].beforeRebuild);
  saveMap(old, f("again"));  // and saving it again keeps that
  for (const auto& l : openMap(f("again")).landmarks) EXPECT_TRUE(l.seen[0].beforeRebuild);
}
TEST(Report, SaysWhatRebuildingDoesNotCover) {
  Drive d;
  d.mark(5, true), d.mark(60, true);
  const auto has = [&](const char* what) { return surveyReport(d.map, {}).find(what) != std::string::npos; };
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  EXPECT_FALSE(has("changed after the points were rebuilt"));
  EXPECT_FALSE(has("not the rebuilt points"));
  d.map.rebuilt->pathChanged = true;
  d.map.landmarks[1].seen[0].beforeRebuild = true;
  EXPECT_TRUE(has("changed after the points were rebuilt"));
  EXPECT_TRUE(has("P60 was marked before the points were rebuilt"));
  d.map.landmarks[0].seen[0].beforeRebuild = true;
  EXPECT_TRUE(has("P5, P60 were marked before the points were rebuilt"));
  d.map.rebuilt.reset();
  EXPECT_FALSE(has("not the rebuilt points"));
}
TEST(Rebuilt, JudgesTheShapeOfTheWholePath) {
  Map m;  // 3 km, a position each meter
  for (int k = 0; k < 3000; ++k) m.trajectory.push_back({double(k), Vector3d(k, 0, 0), {0, 0, 0}, k});
  m.rebuilt = RebuildRecord{0.05, true, 3000, 0};
  const auto before = m.trajectory;
  // Moved as a whole, and rounded as saving rounds it.
  const Eigen::AngleAxisd turn(1.0, Vector3d::UnitZ());
  for (auto& p : m.trajectory) {
    p.position = (turn * p.position + Vector3d(10, 20, 3)).cast<float>().cast<double>();
    p.rollPitchYaw.z() = float(1.0);
  }
  noteBent(m, before);
  EXPECT_FALSE(m.rebuilt->pathChanged);
  // Bent by 5 cm, so gently that no step changes by 0.1 mm.
  m.rebuilt->pathChanged = false;
  m.trajectory = before;
  for (std::size_t k = 0; k < m.trajectory.size(); ++k) m.trajectory[k].position.z() = 0.05 * std::sin(M_PI * double(k) / 2999);
  noteBent(m, before);
  EXPECT_TRUE(m.rebuilt->pathChanged);
}
TEST(Rebuilt, TheMarkStaysWithItsSightingWhenNodesAreDeleted) {
  Drive d;
  d.mark(5, true), d.mark(150, true);
  d.map.landmarks[1].seen[0].beforeRebuild = true;
  const Map out = deleteStretch(d.map, {20, 29});
  EXPECT_FALSE(out.landmarks[0].seen[0].beforeRebuild);
  EXPECT_TRUE(out.landmarks[1].seen[0].beforeRebuild);
  EXPECT_EQ(out.landmarks[1].seen[0].keyframe, 140u);
}
TEST(Report, SaysWhenOnlySomeSightingsAreFromBeforeTheRebuild) {
  Drive d;
  d.mark(5, true);
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  d.map.landmarks[0].seen.push_back(sightingOf(d.map, 6));
  d.map.landmarks[0].seen[0].beforeRebuild = true;
  const std::string html = surveyReport(d.map, {});
  EXPECT_NE(html.find("Some of what P5 saw was marked before the points were rebuilt"), std::string::npos);
  EXPECT_EQ(html.find("P5 was marked before"), std::string::npos);
}
