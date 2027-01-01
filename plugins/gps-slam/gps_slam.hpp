#pragma once
// GPS inside SLAM: which keyframes the recorded fixes can hold, and where, in the map's own frame.
#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/map_optimization.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

struct GpsPlace {
  std::size_t keyframe = 0;
  Eigen::Vector3d at = Eigen::Vector3d::Zero();     // where the keyframe belongs, metres in the map's frame
  Eigen::Vector3d sigma = Eigen::Vector3d::Zero();  // metres
};

// The fixes that are good enough (gpsCovThreshold), turned and shifted to best fit the path, one every gpsSampleDistance.
// The map does not move to the GPS: the GPS comes to the map, which georeferencing then places. Empty if fewer than 3.
std::vector<GpsPlace> gpsPlaces(const std::vector<GnssFix>& fixes, const std::vector<Keyframe>& keyframes, const Config& config);

}  // namespace lio_sam_offline
