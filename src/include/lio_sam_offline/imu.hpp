#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

inline double toSeconds(std::int64_t ns) { return static_cast<double>(ns) / 1e9; }

// Rotates a raw IMU sample into the lidar frame using the configured extrinsics.
// Throws std::runtime_error if it has no orientation: LIO-SAM needs a 9-axis IMU.
ImuSample toLidarFrame(const ImuSample& raw, const Config& config);

// Roll, pitch, yaw with R = Rz(yaw) * Ry(pitch) * Rx(roll).
Eigen::Vector3d rollPitchYaw(const Eigen::Quaterniond& q);

}  // namespace lio_sam_offline
