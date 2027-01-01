#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include <memory>
#include <optional>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/map_optimization.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// Learns speed and IMU bias from the lidar poses, and predicts the sensor's pose between them.
class ImuPreintegration {
 public:
  explicit ImuPreintegration(const Config& config);
  ~ImuPreintegration();

  // `sample` must already be in the lidar frame. Samples must arrive in time order.
  void addImu(const ImuSample& sample);

  // Reports where scan matching placed the sensor (MappingResult::incremental) at `stampNs`.
  void correct(std::int64_t stampNs, const Pose& lidarPose, bool degenerate);
  // Why the estimate was last started again, once; empty if it was not.
  std::string takeRestart();

  // Pose at the first IMU sample at or after `stampNs`, in the same frame as the corrections.
  // Nothing until two corrections have been made, or if the IMU data does not reach that far.
  std::optional<Pose> predict(std::int64_t stampNs);

  // Mean velocity of the sensor between two times, in metres per second along its axes at the first.
  // Nothing when either pose cannot be predicted.
  std::optional<Eigen::Vector3f> velocity(std::int64_t fromNs, std::int64_t toNs);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lio_sam_offline
