#include "utility.hpp"
#define main imuPreintegrationMain
#include "imuPreintegration.cpp"
#undef main
#include "upstream_common.hpp"

namespace upstream {

struct Preintegration::Impl : IMUPreintegration {
  using IMUPreintegration::IMUPreintegration;
};

Preintegration::Preintegration(const std::string& params) : impl_(std::make_shared<Impl>(nodeOptions(params))) {}
void Preintegration::addImu(const RawImu& sample) { impl_->imuHandler(message(sample)); }
bool Preintegration::ready() const { return impl_->doneFirstOpt; }

void Preintegration::correct(std::int64_t stampNs, const Pose& pose) {
  auto m = std::make_shared<nav_msgs::msg::Odometry>();
  m->header.stamp = rclcpp::Time(stampNs);
  tf2::Quaternion q;
  q.setRPY(pose[0], pose[1], pose[2]);
  m->pose.pose.orientation.x = q.x();
  m->pose.pose.orientation.y = q.y();
  m->pose.pose.orientation.z = q.z();
  m->pose.pose.orientation.w = q.w();
  m->pose.pose.position.x = pose[3];
  m->pose.pose.position.y = pose[4];
  m->pose.pose.position.z = pose[5];
  impl_->odometryHandler(m);
}

Pose Preintegration::latest() const {
  const auto state = impl_->imuIntegratorImu_->predict(impl_->prevStateOdom, impl_->prevBiasOdom);
  const auto lidar = state.pose().compose(impl_->imu2Lidar);
  const auto angles = lidar.rotation().rpy();
  return {float(angles.x()), float(angles.y()), float(angles.z()), float(lidar.x()), float(lidar.y()), float(lidar.z())};
}

}  // namespace upstream
