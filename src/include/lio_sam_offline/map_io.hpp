#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <string>
#include <vector>

namespace lio_sam_offline {

using MapCloud = pcl::PointCloud<pcl::PointXYZI>;

struct TrajectoryPoint {
  double time;  // seconds
  Eigen::Vector3d position;
};

struct Map {
  MapCloud::Ptr cloud;
  std::vector<TrajectoryPoint> trajectory;  // empty when opened from a single file
};

// Opens a map folder (GlobalMap.pcd, plus transformations.pcd if present) or a .pcd/.ply file.
// Throws std::runtime_error if it cannot be read or holds no points.
Map openMap(const std::string& path);

// Writes binary .pcd or .ply, chosen by extension. An existing file is replaced only once the
// new one is complete. Throws std::runtime_error on failure.
void exportCloud(const MapCloud& cloud, const std::string& path);

}  // namespace lio_sam_offline
