#include "utility.hpp"
#include "lio_sam/msg/cloud_info.hpp"
#define private public
#define protected public
#define main imageProjectionMain
#include "imageProjection.cpp"
#undef main
#define main featureExtractionMain
#include "featureExtraction.cpp"
#undef main
#undef private
#undef protected
#include "upstream_common.hpp"

namespace upstream {

struct Front::Impl {
  ImageProjection projection;
  FeatureExtraction extraction;
  explicit Impl(const rclcpp::NodeOptions& o) : projection(o), extraction(o) {}
};

Front::Front(const std::string& params) : impl_(std::make_shared<Impl>(nodeOptions(params))) {}
void Front::addImu(const RawImu& sample) { impl_->projection.imuHandler(message(sample)); }

bool Front::process(std::int64_t stampNs, const std::vector<RawPoint>& points, FrontOutput& out) {
  pcl::PointCloud<VelodynePointXYZIRT> cloud;
  for (const auto& p : points) {
    VelodynePointXYZIRT q;
    q.x = p.x, q.y = p.y, q.z = p.z, q.intensity = p.intensity, q.ring = p.ring, q.time = p.time;
    cloud.push_back(q);
  }
  auto m = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *m);
  m->header.stamp = rclcpp::Time(stampNs);

  // Upstream works on the oldest of three queued scans, so queue this one three times.
  auto& projection = impl_->projection;
  projection.cloudQueue.assign(2, *m);
  projection.cloudInfo.header.stamp = rclcpp::Time(std::int64_t{1});
  projection.cloudHandler(m);
  if (rclcpp::Time(projection.cloudInfo.header.stamp).nanoseconds() != stampNs) return false;

  auto info = std::make_shared<lio_sam::msg::CloudInfo>(projection.cloudInfo);
  pcl::PointCloud<PointType> deskewed;
  pcl::fromROSMsg(info->cloud_deskewed, deskewed);
  out.cloud = fromCloud(deskewed);
  out.rollPitchYaw = {info->imu_roll_init, info->imu_pitch_init, info->imu_yaw_init};
  impl_->extraction.laserCloudInfoHandler(info);
  out.corners = fromCloud(*impl_->extraction.cornerCloud);
  out.surfaces = fromCloud(*impl_->extraction.surfaceCloud);
  return true;
}

}  // namespace upstream
