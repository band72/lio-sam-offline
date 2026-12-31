#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <limits>
#include <set>
#include <tuple>

#include "../src/platform.hpp"
#include "bag_writer.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "localize.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "lio_sam_offline/rebuild.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;
namespace fs = std::filesystem;

namespace {

// 4 s along y at 0.5 m/s in the closed box, once recorded and mapped.
class Rebuild : public testing::Test {
 protected:
  static void SetUpTestSuite() {
    folder_ = fs::temp_directory_path() / ("lio_rebuild_" + std::to_string(platform::processId()));
    fs::create_directories(folder_);
    config_ = boxConfig();
    config_.pointCloudTopic = "/points", config_.imuTopic = "/imu";
    config_.imuAccNoise = 0.1f, config_.imuGyrNoise = 0.01f, config_.imuRPYWeight = 0;
    write(bag(), 100);
    write(other(), 5000);
    Mapper m(config_);
    mapBag(bag(), config_, m, {});
    map_ = new Map(toMap(m));
  }
  static void TearDownTestSuite() {
    delete map_;
    fs::remove_all(folder_);
  }
  static void write(const std::string& path, double start) {
    std::vector<LidarScan> scans;
    std::vector<ImuSample> imu;
    for (int i = 0; i < 40; ++i) scans.push_back(boxScan(start + 0.1 * i, 0, 0.05 * i - 1, 0, {0, 0.5}));
    for (int i = -50; i <= 40 * 50 + 50; ++i)
      imu.push_back(imuAt(start + i * 0.002)), imu.back().linearAcceleration.z() = 9.80511;
    writeBag(path, scans, imu);
  }
  static std::string bag() { return (folder_ / "box.mcap").string(); }
  static std::string other() { return (folder_ / "other.mcap").string(); }
  static fs::path folder_;
  static Config config_;
  static Map* map_;
};
fs::path Rebuild::folder_;
Config Rebuild::config_;
Map* Rebuild::map_ = nullptr;

// How far a point is from the box or its pillar. The map begins where the scanner did, at y = -1.
double offWall(const pcl::PointXYZI& p) {
  const double x = p.x, y = p.y - 1.0;
  return std::min({std::abs(std::abs(x) - 10), std::abs(std::abs(y) - 6), std::abs(std::abs(double(p.z)) - 1),
                   std::abs(std::hypot(x - 5, y - 2) - 0.5)});
}

}  // namespace

TEST_F(Rebuild, KeepsEveryPointWithoutThinning) {
  const Rebuilt r = rebuildMap(*map_, bag(), config_, {0, true, 0});
  EXPECT_EQ(r.scans, 40u);
  EXPECT_EQ(r.missing, 0u);
  EXPECT_EQ(r.map.cloud->size(), 40u * 1800 * 16);
  EXPECT_EQ(r.measured, r.map.cloud->size());
  EXPECT_GT(r.map.cloud->size(), 10 * map_->cloud->size());
  std::size_t off = 0;
  for (const auto& p : *r.map.cloud) off += offWall(p) > 0.05;
  EXPECT_LT(double(off) / double(r.map.cloud->size()), 0.02);
}
TEST_F(Rebuild, LeavesThePathAndTheRestAlone) {
  Map m = *map_;
  Landmark l;
  l.name = "A", l.seen = {sightingOf(m, 5)}, l.surveyed = Vector3d(1, 2, 3);
  m.landmarks = {l};
  m.unadjusted = m.trajectory;
  const Map r = rebuildMap(m, bag(), config_).map;
  ASSERT_EQ(r.trajectory.size(), m.trajectory.size());
  for (std::size_t k = 0; k < m.trajectory.size(); ++k) EXPECT_EQ(r.trajectory[k].position, m.trajectory[k].position);
  EXPECT_LT((positionOf(r, r.landmarks[0].seen[0]) - positionOf(m, l.seen[0])).norm(), 1e-12);
  EXPECT_EQ(r.unadjusted.size(), m.unadjusted.size());
  EXPECT_EQ(r.scans.size(), m.scans.size());
  EXPECT_TRUE(r.landmarks[0].seen[0].beforeRebuild);
}
TEST_F(Rebuild, AgainMarksWhatWasMarkedSinceAndForgetsThatThePathChanged) {
  Map m = rebuildMap(*map_, bag(), config_, {0.2, true, 0}).map;
  Landmark l;
  l.name = "A", l.seen = {sightingOf(m, 5)};
  m.landmarks = {l};
  m.rebuilt->pathChanged = true;
  EXPECT_FALSE(m.landmarks[0].seen[0].beforeRebuild);
  const Map again = rebuildMap(m, bag(), config_, {0.2, true, 0}).map;
  EXPECT_TRUE(again.landmarks[0].seen[0].beforeRebuild);
  EXPECT_FALSE(again.rebuilt->pathChanged);
}
TEST_F(Rebuild, ThinsToTheSpacing) {
  std::size_t before = std::numeric_limits<std::size_t>::max();
  for (const double spacing : {0.05, 0.1, 0.4}) {
    const Rebuilt r = rebuildMap(*map_, bag(), config_, {spacing, true, 0});
    std::set<std::tuple<int, int, int>> cubes;
    for (const auto& p : *r.map.cloud)
      cubes.insert({int(std::floor(p.x / spacing)), int(std::floor(p.y / spacing)), int(std::floor(p.z / spacing))});
    EXPECT_EQ(cubes.size(), r.map.cloud->size());  // one in each
    EXPECT_LT(r.map.cloud->size(), before);
    EXPECT_EQ(r.measured, 40u * 1800 * 16);
    before = r.map.cloud->size();
  }
}
TEST_F(Rebuild, KeepsTheScaleOfALocalizedMap) {
  constexpr double k = 1.01;  // far more than real, so that it shows
  LocalizeOptions o;
  o.scale = true;
  std::vector<Landmark> targets;
  for (const Vector3d& p : {Vector3d(0, 0, 0), Vector3d(10, 0, 0), Vector3d(0, 10, 0)}) {
    const std::string name = "P" + std::to_string(targets.size());
    o.sources.push_back({name, {}, p});
    targets.push_back({name, {}, Vector3d(k * p.x(), k * p.y(), 0)});
  }
  const Map wide = applyLocalization(*map_, planLocalization(*map_, targets, o));
  const auto a = rebuildMap(*map_, bag(), config_, {0, true, 0}).map, b = rebuildMap(wide, bag(), config_, {0, true, 0}).map;
  ASSERT_EQ(a.cloud->size(), b.cloud->size());
  for (std::size_t i = 0; i < a.cloud->size(); i += 97) {
    EXPECT_NEAR(b.cloud->at(i).x, k * a.cloud->at(i).x, 1e-4) << i;
    EXPECT_NEAR(b.cloud->at(i).y, k * a.cloud->at(i).y, 1e-4) << i;
    EXPECT_NEAR(b.cloud->at(i).z, a.cloud->at(i).z, 1e-4) << i;
  }
}
TEST_F(Rebuild, FollowsTheCorrectedPath) {
  const std::size_t last = map_->trajectory.size() - 1;
  const Map moved = moveStretch(*map_, {0, last}, {{0, 0, 3}, {0, 0, 0}}, 0);
  const auto a = rebuildMap(*map_, bag(), config_, {0, true, 0}).map, b = rebuildMap(moved, bag(), config_, {0, true, 0}).map;
  ASSERT_EQ(a.cloud->size(), b.cloud->size());
  for (std::size_t i = 0; i < a.cloud->size(); i += 997) EXPECT_NEAR(b.cloud->at(i).z - a.cloud->at(i).z, 3, 1e-4);
  // Raised at one keyframe only: the scans between it and its neighbours follow in part, without a jump.
  ASSERT_GE(last, 4u);
  const Map bent = moveStretch(*map_, {2, 2}, {{0, 0, 1}, {0, 0, 0}}, 0);
  const Map c = rebuildMap(bent, bag(), config_, {0, true, 0}).map;
  double most = 0, between = 0;
  for (std::size_t i = 0; i < a.cloud->size(); i += 7) {
    const double up = c.cloud->at(i).z - a.cloud->at(i).z;
    most = std::max(most, up);
    if (up > 0.3 && up < 0.7) ++between;
  }
  EXPECT_NEAR(most, 1, 1e-4);
  EXPECT_GT(between, 0);
}
TEST_F(Rebuild, TheResultCanBeEditedAndSaved) {
  const Map r = rebuildMap(*map_, bag(), config_, {0.1, true, 0}).map;
  std::size_t points = 0;
  for (const auto& s : r.sizes) points += s.corners + s.surfaces;
  EXPECT_EQ(points, r.cloud->size());
  const Map up = moveStretch(r, {0, r.trajectory.size() - 1}, {{0, 0, 1}, {0, 0, 0}}, 0);
  EXPECT_NEAR(up.cloud->back().z - r.cloud->back().z, 1, 1e-5);
  const auto to = (folder_ / "saved").string();
  saveMap(r, to);
  const Map again = openMap(to);
  EXPECT_EQ(again.cloud->size(), r.cloud->size());
  EXPECT_EQ(again.sizes.size(), r.sizes.size());
  // And rebuilt again. Saving rounds the path in its last digits, which can put a point into the next cube.
  EXPECT_NEAR(double(rebuildMap(again, bag(), config_, {0.1, true, 0}).map.cloud->size()), double(r.cloud->size()), 40);
}
TEST_F(Rebuild, TheMapRemembersHowItWasRebuilt) {
  const auto before = (folder_ / "not-rebuilt").string(), to = (folder_ / "remembered").string();
  saveMap(*map_, before);
  EXPECT_FALSE(openMap(before).rebuilt);
  Map r = rebuildMap(*map_, bag(), config_, {0.125, true, 0}).map;
  r = moveStretch(r, {0, 2}, {{0, 0, 1}, {0, 0, 0}}, 0);  // editing it does not make it forget
  ASSERT_TRUE(r.landmarks.empty());
  saveMap(r, to);
  r = openMap(to);
  ASSERT_TRUE(r.rebuilt);
  EXPECT_EQ(r.rebuilt->spacing, 0.125);
  EXPECT_TRUE(r.rebuilt->everyScan);
  EXPECT_EQ(r.rebuilt->scans, 40u);
  EXPECT_EQ(r.rebuilt->missing, 0u);
  r = rebuildMap(r, bag(), config_, {0, false, 0}).map;  // the last time counts
  ASSERT_TRUE(r.rebuilt);
  EXPECT_EQ(r.rebuilt->spacing, 0);
  EXPECT_FALSE(r.rebuilt->everyScan);
  EXPECT_EQ(r.rebuilt->scans, map_->trajectory.size());
}
TEST_F(Rebuild, KeyframesOnlyAndMapsWithoutScans) {
  const auto few = rebuildMap(*map_, bag(), config_, {0, false, 0});
  EXPECT_EQ(few.scans, map_->trajectory.size());
  EXPECT_EQ(few.missing, 0u);
  Map old = *map_;
  old.scans.clear();
  for (auto& p : old.trajectory) p.timeNs = 0;  // only the rounded time
  EXPECT_EQ(rebuildMap(old, bag(), config_, {0, true, 0}).scans, map_->trajectory.size());
}
TEST_F(Rebuild, SaysWhatCannotWork) {
  const auto says = [&](const Map& m, const std::string& from, RebuildOptions o, const char* text) {
    try {
      rebuildMap(m, from, config_, o);
      ADD_FAILURE() << "no error: " << text;
    } catch (const std::runtime_error& e) {
      EXPECT_NE(std::string(e.what()).find(text), std::string::npos) << e.what();
    }
  };
  says(*map_, other(), {}, "not the recording");
  says(*map_, bag(), {0, true, 1000000}, "larger spacing");
  says(*map_, bag(), {-1, true, 0}, "spacing");
  says(*map_, bag(), {0.001, true, 0}, "spacing");
  Map bare;
  bare.cloud = map_->cloud;
  says(bare, bag(), {}, "no path");
  int calls = 0;
  EXPECT_THROW(rebuildMap(*map_, bag(), config_, {}, [&](const RebuildProgress& p) { return ++calls < 3 && p.scansTotal == 40; }),
               std::runtime_error);
  EXPECT_EQ(calls, 3);
}
TEST_F(Rebuild, IsRepeatable) {
  const auto a = rebuildMap(*map_, bag(), config_).map, b = rebuildMap(*map_, bag(), config_).map;
  ASSERT_EQ(a.cloud->size(), b.cloud->size());
  for (std::size_t i = 0; i < a.cloud->size(); ++i)
    ASSERT_TRUE(a.cloud->at(i).getVector3fMap() == b.cloud->at(i).getVector3fMap());
}
