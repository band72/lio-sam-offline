#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include <deque>
#include <optional>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// One scan as an ordered range image, with each point moved to where the sensor
// would have seen it at the start of the scan.
struct ProjectedScan {
  std::int64_t stampNs = 0;
  MapCloud cloud;                                             // ring by ring, left to right
  std::vector<int> column;                                    // per point: range image column
  std::vector<float> range;                                   // per point: meters
  std::vector<int> ringBegin;                                 // per ring: index of its first point; one extra entry marks the end
  bool imuAvailable = false;                                  // false: motion was not corrected
  Eigen::Vector3f imuRollPitchYaw = Eigen::Vector3f::Zero();  // at the start of the scan
};

class ImageProjection {
 public:
  explicit ImageProjection(const Config& config) : config_(config) {}

  // `sample` must already be in the lidar frame. Samples must arrive in time order.
  void addImu(const ImuSample& sample) { imu_.push_back(sample); }

  // Returns nothing if the IMU samples so far do not span the whole scan.
  // Scans must arrive in time order: IMU samples older than the scan are discarded.
  // `velocity` is the sensor's own, in meters per second along its axes at the start of the scan.
  std::optional<ProjectedScan> project(const LidarScan& scan, const Eigen::Vector3f& velocity = Eigen::Vector3f::Zero());

  // All points of the scan within range, moved in the same way but neither sorted nor left out. Same conditions as project().
  std::optional<MapCloud> straighten(const LidarScan& scan, const Eigen::Vector3f& velocity);

 private:
  bool prepare(const LidarScan& scan);  // false if the IMU samples do not span the scan. Discards older ones
  Config config_;
  std::deque<ImuSample> imu_;
};

}  // namespace lio_sam_offline
