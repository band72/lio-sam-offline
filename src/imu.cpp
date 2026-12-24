#include "lio_sam_offline/imu.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lio_sam_offline {

ImuSample toLidarFrame(const ImuSample& raw, const Config& config) {
  if (!(raw.orientation.norm() >= 0.1))
    throw std::runtime_error("the IMU data has no orientation; LIO-SAM needs a 9-axis IMU");
  ImuSample out = raw;
  out.linearAcceleration = config.extrinsicRot * raw.linearAcceleration;
  out.angularVelocity = config.extrinsicRot * raw.angularVelocity;
  out.orientation = raw.orientation * Eigen::Quaterniond(config.extrinsicRPY);
  return out;
}

Eigen::Vector3d rollPitchYaw(const Eigen::Quaterniond& q) {
  const Eigen::Matrix3d r = q.normalized().toRotationMatrix();
  return {std::atan2(r(2, 1), r(2, 2)), -std::asin(std::clamp(r(2, 0), -1.0, 1.0)), std::atan2(r(1, 0), r(0, 0))};
}

}  // namespace lio_sam_offline
