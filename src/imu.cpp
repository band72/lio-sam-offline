#include "lio_sam_offline/imu.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lio_sam_offline {

ImuSample toLidarFrame(const ImuSample& raw, const Config& config) {
  if (!(raw.orientation.norm() >= 0.1))
    throw std::runtime_error("the IMU data has no orientation; set imuHasOrientation to false if it cannot measure one");
  ImuSample out = raw;
  out.linearAcceleration = config.extrinsicRot * raw.linearAcceleration;
  out.angularVelocity = config.extrinsicRot * raw.angularVelocity;
  out.orientation = raw.orientation * Eigen::Quaterniond(config.extrinsicRPY);
  return out;
}

ImuSample ImuPreparer::operator()(ImuSample raw) {
  if (config_.imuAccelerationInG)
    raw.linearAcceleration *= config_.imuGravity;
  else if (!started_ && config_.sensor == SensorType::Livox && raw.linearAcceleration.norm() < 3)
    throw std::runtime_error("the IMU seems to report acceleration in g: set imuAccelerationInG to true");
  if (config_.imuHasOrientation) {
    started_ = true;
    return toLidarFrame(raw, config_);
  }

  raw.orientation.setIdentity();  // replaced below
  ImuSample out = toLidarFrame(raw, config_);
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const double pull = out.linearAcceleration.norm();
  if (!started_) {
    if (pull > 0) attitude_ = Eigen::Quaterniond::FromTwoVectors(out.linearAcceleration, up);
    firstNs_ = out.stampNs;
    started_ = true;
  } else {
    const double dt = std::max(0.0, toSeconds(out.stampNs - lastNs_)), angle = out.angularVelocity.norm() * dt;
    if (angle > 0) attitude_ = attitude_ * Eigen::AngleAxisd(angle, out.angularVelocity.normalized());
    // Averages gravity from the start, then over the last few seconds, so that walking or braking does not tilt it.
    constexpr double kSeconds = 5;
    const double share = std::min(1.0, dt / std::min(kSeconds, toSeconds(out.stampNs - firstNs_) + dt));
    if (std::abs(pull / config_.imuGravity - 1) < 0.3) {
      const auto level = Eigen::Quaterniond::FromTwoVectors(attitude_ * out.linearAcceleration, up);
      attitude_ = (Eigen::Quaterniond::Identity().slerp(share, level) * attitude_).normalized();
    }
  }
  lastNs_ = out.stampNs;
  out.orientation = attitude_;
  return out;
}

Eigen::Vector3d rollPitchYaw(const Eigen::Quaterniond& q) {
  const Eigen::Matrix3d r = q.normalized().toRotationMatrix();
  return {std::atan2(r(2, 1), r(2, 2)), -std::asin(std::clamp(r(2, 0), -1.0, 1.0)), std::atan2(r(1, 0), r(0, 0))};
}

}  // namespace lio_sam_offline
