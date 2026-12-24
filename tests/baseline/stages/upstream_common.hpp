#pragma once
// Include after upstream's utility.hpp.
#include "upstream.hpp"

namespace upstream {

inline rclcpp::NodeOptions nodeOptions(const std::string& params) {
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", params, "-p", "loopClosureEnableFlag:=false", "--log-level", "fatal"});
  return options;
}

inline sensor_msgs::msg::Imu::SharedPtr message(const RawImu& s) {
  auto m = std::make_shared<sensor_msgs::msg::Imu>();
  m->header.stamp = rclcpp::Time(s.stampNs);
  m->orientation.x = s.orientation[0];
  m->orientation.y = s.orientation[1];
  m->orientation.z = s.orientation[2];
  m->orientation.w = s.orientation[3];
  m->angular_velocity.x = s.angularVelocity[0];
  m->angular_velocity.y = s.angularVelocity[1];
  m->angular_velocity.z = s.angularVelocity[2];
  m->linear_acceleration.x = s.linearAcceleration[0];
  m->linear_acceleration.y = s.linearAcceleration[1];
  m->linear_acceleration.z = s.linearAcceleration[2];
  return m;
}

inline pcl::PointCloud<PointType>::Ptr toCloud(const std::vector<Point>& points) {
  pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>);
  for (const auto& p : points) {
    PointType q;
    q.x = p[0], q.y = p[1], q.z = p[2], q.intensity = p[3];
    cloud->push_back(q);
  }
  return cloud;
}

inline std::vector<Point> fromCloud(const pcl::PointCloud<PointType>& cloud) {
  std::vector<Point> points;
  for (const auto& p : cloud) points.push_back({p.x, p.y, p.z, p.intensity});
  return points;
}

}  // namespace upstream
