#pragma once
// A small map whose keyframes, points and landmarks are known exactly.
#include <pcl/common/transforms.h>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Each keyframe sees the same `corners` and `surfaces`, given in its own frame.
inline Map makeMap(const std::vector<TrajectoryPoint>& path, const std::vector<Eigen::Vector3d>& corners,
                   const std::vector<Eigen::Vector3d>& surfaces) {
  Map map;
  map.cloud.reset(new MapCloud);
  map.trajectory = path;
  for (const auto* points : {&corners, &surfaces})
    for (const auto& p : path)
      for (const auto& local : *points) {
        const Eigen::Vector3d at = p.transform() * local;
        pcl::PointXYZI q;
        q.x = float(at.x()), q.y = float(at.y()), q.z = float(at.z()), q.intensity = 1;
        map.cloud->push_back(q);
      }
  map.sizes.assign(path.size(), {std::uint32_t(corners.size()), std::uint32_t(surfaces.size())});
  return map;
}

}  // namespace lio_sam_offline
