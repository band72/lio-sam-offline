#include <gtest/gtest.h>

#include <cmath>

#include "clean.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

namespace {

using V = Eigen::Vector3d;

// Five keyframes 4 s apart, all seeing a wall 20 m ahead. Only the third also sees a car in front of it, and each sees
// the roof of its own vehicle just above the scanner.
Map street() {
  Map map;
  map.cloud.reset(new MapCloud);
  for (int k = 0; k < 5; ++k) {
    const V at(0, double(k) - 2, 0);
    std::uint32_t n = 0;
    const auto add = [&](double x, double y, double z) {
      pcl::PointXYZI p;
      p.x = float(x), p.y = float(y), p.z = float(z);
      map.cloud->push_back(p), ++n;
    };
    for (double y = -8; y <= 8; y += 0.1)
      for (double z = -1.5; z <= 2; z += 0.1) add(20, y, z);
    if (k == 2)
      for (double y = -1; y <= 1; y += 0.1)
        for (double z = -1; z <= 0.5; z += 0.1) add(10, y, z);
    for (double x = 1; x <= 2; x += 0.1)
      for (double y = -0.5; y <= 0.5; y += 0.1) add(at.x() + x, at.y() + y, at.z() - 0.3);
    map.sizes.push_back({0, n});
    map.trajectory.push_back({4.0 * k, at.cast<double>()});
    map.trajectory.back().timeNs = 4'000'000'000LL * k;
  }
  return map;
}
std::size_t count(const Map& map, const std::function<bool(const pcl::PointXYZI&)>& is) {
  std::size_t n = 0;
  for (const auto& p : *map.cloud) n += is(p);
  return n;
}
const auto car = [](const pcl::PointXYZI& p) { return std::abs(p.x - 10) < 0.01; };
const auto wall = [](const pcl::PointXYZI& p) { return std::abs(p.x - 20) < 0.01; };
const auto roof = [](const pcl::PointXYZI& p) { return p.x < 2.5; };

}  // namespace

TEST(CleanMap, RemovesWhatOtherPassesSeeThroughAndKeepsTheRest) {
  const Map map = street();
  const auto done = cleanMap(map, {});
  EXPECT_LT(count(done.map, car), count(map, car) / 10);
  EXPECT_EQ(count(done.map, wall), count(map, wall));
  EXPECT_EQ(done.removed, map.cloud->size() - done.map.cloud->size());
  std::size_t total = 0;
  for (const auto& s : done.map.sizes) total += s.corners + s.surfaces;
  EXPECT_EQ(total, done.map.cloud->size());
}

TEST(CleanMap, TheSelfBoxRemovesTheVehicle) {
  CleanOptions options;
  options.selfBox = {0.5, 2.5, -1, 1, -0.5, 0};
  const Map map = street();
  const auto done = cleanMap(map, options);
  EXPECT_EQ(count(done.map, roof), 0u);
  EXPECT_EQ(count(done.map, wall), count(map, wall));
}

TEST(CleanMap, TheSelfBoxIsAlsoASettingOfTheRun) {
  Config c = boxConfig();
  c.selfBox = {-100, 100, -100, 100, -100, 100};  // everything
  Mapper m(c);
  m.addScan(boxScan(100, 0, 0, 0, {0, 0}));
  for (int i = -50; i <= 100; ++i) m.addImu(imuAt(100 + i * 0.002));
  m.finish();
  EXPECT_EQ(m.mapped(), 0u);
}
