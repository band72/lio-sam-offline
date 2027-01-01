#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "../src/platform.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

Config quietConfig() {
  Config c = boxConfig();
  c.imuAccNoise = 0.1f;
  c.imuGyrNoise = 0.01f;
  c.imuAccBiasN = 1e-3f;
  c.imuGyrBiasN = 1e-4f;
  c.imuRPYWeight = 0;
  return c;
}
// 0.5 m/s along y for `scans` scans at 10 Hz. Scan number `empty` (from 1) has no points.
void feed(Mapper& m, int scans, int empty = 0) {
  int next = 0;
  for (int i = -50; i <= scans * 50 + 50; ++i) {
    const double t = 100 + i * 0.002;
    if (next < scans && t >= 100 + 0.1 * next) {
      LidarScan scan = boxScan(100 + 0.1 * next, 0, 0.05 * next, 0, {0, 0.5});
      if (++next == empty) scan.points.clear();
      m.addScan(std::move(scan));
    }
    auto s = imuAt(t);
    s.linearAcceleration.z() = 9.80511;
    m.addImu(s);
  }
  m.finish();
}
std::size_t count(const SlamLog& log, SlamEvent::Kind kind) {
  std::size_t n = 0;
  for (const auto& e : log.events)
    if (e.kind == kind) n += e.scans;
  return n;
}
struct TempDir {
  fs::path path = fs::temp_directory_path() / ("lio_slamlog_" + std::to_string(platform::processId()));
  TempDir() { fs::remove_all(path), fs::create_directories(path); }
  ~TempDir() { fs::remove_all(path); }
};
std::string textOf(const fs::path& p) {
  std::ostringstream s;
  s << std::ifstream(p).rdbuf();
  return s.str();
}

}  // namespace

TEST(SlamLog, RecordsASkippedScanWithItsNumberAndReason) {
  Mapper m(quietConfig());
  feed(m, 10, 4);
  const auto log = toMap(m).slam;
  ASSERT_TRUE(log);
  ASSERT_EQ(count(*log, SlamEvent::ScanSkipped), 1u);
  for (const auto& e : log->events)
    if (e.kind == SlamEvent::ScanSkipped) {
      EXPECT_EQ(e.firstScan, 4u);
      EXPECT_NE(e.detail.find("no points"), std::string::npos) << e.detail;
    }
}

TEST(SlamLog, JoinsScansWithTooFewFeaturesIntoOneStretch) {
  Config c = quietConfig();
  c.surfFeatureMinValidNum = 1000000;  // no scan has enough
  Mapper m(c);
  feed(m, 10);
  const auto log = toMap(m).slam;
  ASSERT_TRUE(log);
  ASSERT_EQ(log->events.size(), 1u);
  EXPECT_EQ(log->events[0].kind, SlamEvent::FewFeatures);
  EXPECT_EQ(log->events[0].firstScan, 2u);  // the first scan starts the map and is matched to nothing
  EXPECT_EQ(log->events[0].scans, 9u);
}

TEST(SlamLog, SaysWhyTheImuEstimateRestarted) {
  ImuPreintegration p(quietConfig());
  EXPECT_TRUE(p.takeRestart().empty());
  for (int i = 0; i < 400; ++i) {
    ImuSample s = imuAt(100 + i * 0.002);
    s.linearAcceleration = {5000, 0, 9.80511};  // 500 m/s after a tenth of a second
    p.addImu(s);
  }
  p.correct(std::llround(100.1e9), {}, false);
  p.correct(std::llround(100.2e9), {}, false);
  EXPECT_FALSE(p.takeRestart().empty());
  EXPECT_TRUE(p.takeRestart().empty());  // said once
}

TEST(SlamLog, IsSavedWithTheMapAlsoWhenNothingWentWrong) {
  Mapper m(quietConfig());
  feed(m, 10);
  TempDir dir;
  Map map = toMap(m);
  ASSERT_TRUE(map.slam);
  map.slam->events.clear();
  map.slam->recording = "walk.bag";
  saveMap(map, (dir.path / "clean").string());
  const Map clean = openMap((dir.path / "clean").string());
  ASSERT_TRUE(clean.slam);
  EXPECT_TRUE(clean.slam->events.empty());
  EXPECT_EQ(clean.slam->recording, "walk.bag");

  map.slam->events.push_back({SlamEvent::WeakGeometry, map.trajectory.back().timeNs, map.trajectory.back().timeNs, 7, 3,
                              "2 directions, \"quoted\", not fixed"});
  saveMap(map, (dir.path / "weak").string());
  const Map weak = openMap((dir.path / "weak").string());
  ASSERT_TRUE(weak.slam);
  ASSERT_EQ(weak.slam->events.size(), 1u);
  EXPECT_EQ(weak.slam->events[0].kind, SlamEvent::WeakGeometry);
  EXPECT_EQ(weak.slam->events[0].firstScan, 7u);
  EXPECT_EQ(weak.slam->events[0].scans, 3u);
}

TEST(SlamLog, ExportsAsCsvAndHtmlWithWhereAndWhatToDo) {
  Mapper m(quietConfig());
  feed(m, 20);
  Map map = toMap(m);
  map.origin = Eigen::Vector3d(1000, 2000, 100);
  const auto& at = map.trajectory.back();
  map.slam->events = {{SlamEvent::WeakGeometry, at.timeNs, at.timeNs, 19, 2, "<2> directions"}};
  TempDir dir;
  exportSlamLog(map, (dir.path / "log.csv").string());
  const std::string csv = textOf(dir.path / "log.csv");
  EXPECT_NE(csv.find("time_s,scan,scans,warning,detail,x,y,z,what_to_do"), std::string::npos) << csv;
  EXPECT_NE(csv.find(",19,2,Weak geometry,"), std::string::npos) << csv;
  EXPECT_NE(csv.find(",2000."), std::string::npos) << csv;  // y, in survey coordinates, under 1 m along
  exportSlamLog(map, (dir.path / "log.html").string());
  const std::string html = textOf(dir.path / "log.html");
  EXPECT_NE(html.find("&lt;2&gt; directions"), std::string::npos);
  EXPECT_NE(html.find("Weak geometry"), std::string::npos);

  map.slam->events.clear();
  exportSlamLog(map, (dir.path / "none.csv").string());
  EXPECT_NE(textOf(dir.path / "none.csv").find("no warnings"), std::string::npos);
  map.slam.reset();
  EXPECT_THROW(exportSlamLog(map, (dir.path / "old.csv").string()), std::runtime_error);
}
