#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

inline double toSeconds(std::int64_t ns) { return static_cast<double>(ns) / 1e9; }

// Rotates a raw IMU sample into the lidar frame using the configured extrinsics.
// Throws std::runtime_error if it has no orientation: LIO-SAM needs a 9-axis IMU.
ImuSample toLidarFrame(const ImuSample& raw, const Config& config);

// Prepares samples in time order: converts units, turns them into the lidar frame and, for an IMU without
// orientation, works out roll and pitch from gravity and the gyroscope. Its heading then starts at 0.
class ImuPreparer {
 public:
  explicit ImuPreparer(const Config& config) : config_(config) {}
  ImuSample operator()(ImuSample raw);

 private:
  Config config_;
  bool started_ = false;
  std::int64_t firstNs_ = 0, lastNs_ = 0;
  Eigen::Quaterniond attitude_ = Eigen::Quaterniond::Identity();
};

// Roll, pitch, yaw with R = Rz(yaw) * Ry(pitch) * Rx(roll).
Eigen::Vector3d rollPitchYaw(const Eigen::Quaterniond& q);

}  // namespace lio_sam_offline
