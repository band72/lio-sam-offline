#include "utility.hpp"
#include "lio_sam/msg/cloud_info.hpp"
#include "lio_sam/srv/save_map.hpp"
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#define main mapOptimizationMain
#include "mapOptmization.cpp"
#undef main
#include "upstream_common.hpp"

namespace upstream {

struct Mapping::Impl : mapOptimization {
  using mapOptimization::mapOptimization;
};

Mapping::Mapping(const std::string& params)
    : impl_(std::make_shared<Impl>(nodeOptions(params).use_intra_process_comms(true))) {}

void Mapping::adopt(const std::vector<MapKeyframe>& added, const std::vector<Pose>& all, const Pose& current) {
  auto& m = *impl_;
  for (int i = 0; i < 6; ++i) m.transformTobeMapped[i] = current[i];
  m.laserCloudMapContainer.clear();
  const std::size_t first = all.size() - added.size();
  for (std::size_t i = 0; i < added.size(); ++i) {
    m.cornerCloudKeyFrames.at(first + i) = toCloud(added[i].corners);
    m.surfCloudKeyFrames.at(first + i) = toCloud(added[i].surfaces);
  }
  for (std::size_t i = 0; i < all.size(); ++i) {
    auto& position = m.cloudKeyPoses3D->points.at(i);
    auto& pose = m.cloudKeyPoses6D->points.at(i);
    pose.roll = all[i][0], pose.pitch = all[i][1], pose.yaw = all[i][2];
    position.x = pose.x = all[i][3], position.y = pose.y = all[i][4], position.z = pose.z = all[i][5];
  }
}

Pose Mapping::process(const MapInput& in) {
  auto info = std::make_shared<lio_sam::msg::CloudInfo>();
  info->header.stamp = rclcpp::Time(in.stampNs);
  info->imu_available = in.imuAvailable;
  info->imu_roll_init = in.rollPitchYaw[0];
  info->imu_pitch_init = in.rollPitchYaw[1];
  info->imu_yaw_init = in.rollPitchYaw[2];
  info->odom_available = in.predictionAvailable;
  info->initial_guess_roll = in.predicted[0];
  info->initial_guess_pitch = in.predicted[1];
  info->initial_guess_yaw = in.predicted[2];
  info->initial_guess_x = in.predicted[3];
  info->initial_guess_y = in.predicted[4];
  info->initial_guess_z = in.predicted[5];
  pcl::toROSMsg(*toCloud(in.corners), info->cloud_corner);
  pcl::toROSMsg(*toCloud(in.surfaces), info->cloud_surface);
  impl_->laserCloudInfoHandler(info);
  Pose p;
  pcl::getTranslationAndEulerAngles(impl_->incrementalOdometryAffineBack, p[3], p[4], p[5], p[0], p[1], p[2]);
  return p;
}

std::size_t Mapping::keyframes() const { return impl_->cloudKeyPoses3D->size(); }

}  // namespace upstream
