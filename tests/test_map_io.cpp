#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "lio_sam_offline/map_io.hpp"
#include "../src/platform.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

class MapIo : public testing::Test {
 protected:
  fs::path dir = fs::temp_directory_path() / ("lio_map_" + std::to_string(lio_sam_offline::platform::processId()));
  MapCloud cloud;
  void SetUp() override {
    fs::create_directories(dir);
    for (int i = 0; i < 3; ++i) {
      pcl::PointXYZI p;
      p.x = i;
      p.y = 10.f + i;
      p.z = -i;
      p.intensity = 50.f * i;
      cloud.push_back(p);
    }
  }
  void TearDown() override { fs::remove_all(dir); }
  std::string at(const std::string& name) { return (dir / name).string(); }
  void expectRoundTrip(const std::string& name) {
    exportCloud(cloud, at(name));
    auto m = openMap(at(name));
    ASSERT_EQ(m.cloud->size(), 3u);
    EXPECT_FLOAT_EQ((*m.cloud)[2].y, 12.f);
    EXPECT_FLOAT_EQ((*m.cloud)[2].intensity, 100.f);
    EXPECT_TRUE(m.trajectory.empty());
  }
};

TEST_F(MapIo, PcdRoundTrip) { expectRoundTrip("a.pcd"); }
TEST_F(MapIo, PlyRoundTrip) { expectRoundTrip("a.ply"); }
TEST_F(MapIo, KeepsTheFullCoordinatesOfADoublePly) {
  std::ofstream(at("full.ply")) << "ply\nformat ascii 1.0\nelement vertex 2\nproperty double x\nproperty double y\n"
                                   "property double z\nend_header\n436500.25 3352200.5 8\n436501.25 3352200.5 9\n";
  const auto m = openMap(at("full.ply"));
  ASSERT_EQ(m.cloud->size(), 2u);
  ASSERT_TRUE(m.origin);
  const Eigen::Vector3d last = *m.origin + Eigen::Vector3d((*m.cloud)[1].x, (*m.cloud)[1].y, (*m.cloud)[1].z);
  EXPECT_LT((last - Eigen::Vector3d(436501.25, 3352200.5, 9)).norm(), 1e-3);
}
TEST_F(MapIo, ExtensionIsCaseInsensitive) { expectRoundTrip("a.PLY"); }

TEST_F(MapIo, ExportRejectsUnknownFormat) {
  EXPECT_THROW(exportCloud(cloud, at("a.xyz")), std::runtime_error);
  EXPECT_FALSE(fs::exists(at("a.xyz")));
}
TEST_F(MapIo, ExportToMissingFolderFails) { EXPECT_THROW(exportCloud(cloud, at("no/a.pcd")), std::runtime_error); }
TEST_F(MapIo, ExportLeavesOnlyTheFinishedFile) {
  std::ofstream(at("a.pcd")) << "old";
  exportCloud(cloud, at("a.pcd"));
  EXPECT_EQ(openMap(at("a.pcd")).cloud->size(), 3u);
  EXPECT_EQ(std::distance(fs::directory_iterator(dir), {}), 1);
}

TEST_F(MapIo, OpensFolderWithTrajectory) {
  exportCloud(cloud, at("GlobalMap.pcd"));
  std::ofstream(at("transformations.pcd"))
      << "VERSION 0.7\nFIELDS x y z intensity roll pitch yaw time\nSIZE 4 4 4 4 4 4 4 8\nTYPE F F F F F F F F\n"
         "COUNT 1 1 1 1 1 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA ascii\n"
         "1 2 3 0 0 0 0 1573567236.5\n4 5 6 1 0 0 0 1573567237.5\n";
  auto m = openMap(dir.string());
  EXPECT_EQ(m.cloud->size(), 3u);
  ASSERT_EQ(m.trajectory.size(), 2u);
  EXPECT_DOUBLE_EQ(m.trajectory[1].position.y(), 5.0);
  EXPECT_NEAR(m.trajectory[1].time, 1573567237.5, 1e-3);
}
TEST_F(MapIo, OpensFolderWithoutTrajectory) {
  exportCloud(cloud, at("GlobalMap.pcd"));
  EXPECT_TRUE(openMap(dir.string()).trajectory.empty());
}
TEST_F(MapIo, FolderWithoutMapFails) { EXPECT_THROW(openMap(dir.string()), std::runtime_error); }
TEST_F(MapIo, MissingFileFails) { EXPECT_THROW(openMap(at("none.pcd")), std::runtime_error); }
TEST_F(MapIo, EmptyMapFails) {
  std::ofstream(at("e.pcd")) << "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
                                "WIDTH 0\nHEIGHT 0\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 0\nDATA ascii\n";
  EXPECT_THROW(openMap(at("e.pcd")), std::runtime_error);
}

namespace {
Map lineTo(double x) { return makeMap({{0, {0, 0, 0}, {0, 0, 0}}, {1, {x, 0, 0}, {0, 0, 0}}}, {{0, 1, 0}}, {{0, -1, 0}}); }
double endOf(const std::string& folder) { return openMap(folder).trajectory.back().position.x(); }
}  // namespace

TEST_F(MapIo, ReplacingAMapKeepsTheVersionBefore) {
  const auto job = at("job");
  replaceMap(lineTo(1), job);  // nothing there yet
  EXPECT_EQ(endOf(job), 1);
  EXPECT_FALSE(fs::exists(job + "/previous-version"));
  std::ofstream(job + "/map.las") << "exported";
  std::ofstream(job + "/loops.csv") << "keyframe,earlier_keyframe\n1,0\n";  // which the next version does not have
  replaceMap(lineTo(2), job);
  replaceMap(lineTo(3), job);
  EXPECT_EQ(endOf(job), 3);
  EXPECT_TRUE(openMap(job).loops.empty());
  EXPECT_EQ(endOf(job + "/previous-version"), 2);
  EXPECT_TRUE(openMap(job + "/previous-version").loops.empty());  // files of different versions are not mixed
  EXPECT_EQ(fs::file_size(job + "/map.las"), 8u);
  for (const auto& e : fs::directory_iterator(job)) EXPECT_EQ(e.path().filename().string().find(".saving"), std::string::npos);
}
TEST_F(MapIo, ReplacesOnlyMaps) {
  std::ofstream(at("notes.txt")) << "keep";
  EXPECT_THROW(replaceMap(lineTo(1), dir.string()), std::runtime_error);
  EXPECT_FALSE(fs::exists(at("GlobalMap.pcd")));
}
TEST_F(MapIo, FailedReplacementLeavesTheMap) {
  const auto job = at("job");
  replaceMap(lineTo(1), job);
  EXPECT_THROW(replaceMap(Map{}, job), std::runtime_error);
  EXPECT_EQ(endOf(job), 1);
  // Not enough to write: something is in the way of keeping the version before.
  std::ofstream(job + "/previous-version") << "a file";
  EXPECT_THROW(replaceMap(lineTo(2), job), std::runtime_error);
  EXPECT_EQ(endOf(job), 1);
  for (const auto& e : fs::directory_iterator(job)) EXPECT_EQ(e.path().filename().string().find(".saving"), std::string::npos);
}

// Headers that promise far more than the file holds ended the program inside PCL.
TEST_F(MapIo, RefusesAPcdWhoseHeaderCannotBeTrue) {
  const auto write = [&](const std::string& size, const std::string& count, const std::string& points) {
    std::ofstream(at("bad.pcd")) << "VERSION 0.7\nFIELDS x y z\nSIZE " << size << "\nTYPE F F F\nCOUNT " << count << "\nWIDTH "
                                 << points << "\nHEIGHT 1\nPOINTS " << points << "\nDATA ascii\n1 2 3\n";
    return at("bad.pcd");
  };
  EXPECT_EQ(openMap(write("4 4 4", "1 1 1", "1")).cloud->size(), 1u);
  EXPECT_THROW(openMap(write("4 4 4", "1 1 2000000000", "1")), std::runtime_error);
  EXPECT_THROW(openMap(write("4 4 4", "1 1 -1", "1")), std::runtime_error);
  EXPECT_THROW(openMap(write("4 4 9999999", "1 1 1", "1")), std::runtime_error);
  EXPECT_THROW(openMap(write("4 4 4", "1 1 1", "4000000000")), std::runtime_error);
}
