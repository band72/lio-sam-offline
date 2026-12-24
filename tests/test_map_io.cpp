#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "lio_sam_offline/map_io.hpp"
#include "../src/platform.hpp"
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
