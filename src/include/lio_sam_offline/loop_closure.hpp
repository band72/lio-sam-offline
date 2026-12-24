#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include <Eigen/Geometry>
#include <optional>
#include <vector>

#include "lio_sam_offline/map_optimization.hpp"

namespace lio_sam_offline {

// A place passed twice.
struct LoopCandidate {
  std::size_t now, before;              // keyframe numbers
  std::vector<std::size_t> beforeArea;  // keyframes around `before`, about 1 m apart, all old enough
};

// The nearest keyframe to the last one that is within historyKeyframeSearchRadius and more than
// historyKeyframeSearchTimeDiff older.
std::optional<LoopCandidate> findLoop(const std::vector<Keyframe>& keyframes, const Config& config);

// How `scan` must move to line up with `area`; both are in the map frame. Nothing if they do not
// clearly show the same place. The result depends only on the arguments.
//
// LIO-SAM judges a match by the mean squared distance of every point, so parts of the scan that
// `area` never saw count against it and good matches are rejected. Here most of the scan must land
// on `area` (70% within 0.5 m), and historyKeyframeFitnessScore limits the overlapping part only.
std::optional<Eigen::Affine3f> matchPlaces(const MapCloud& scan, const MapCloud& area, const Config& config);

// The same for places known to be the same: accepts less overlap, and says whether the match is as clear as above.
struct PlaceMatch {
  Eigen::Affine3f fix;
  double share;  // of the scan that lands on `area`
  bool clear;
};
std::optional<PlaceMatch> matchKnownPlace(const MapCloud& scan, const MapCloud& area, const Config& config);

}  // namespace lio_sam_offline
