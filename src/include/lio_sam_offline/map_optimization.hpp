#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include <Eigen/Geometry>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/feature_extraction.hpp"
#include "lio_sam_offline/misclosure.hpp"

namespace lio_sam_offline {

struct Pose {
  float roll = 0, pitch = 0, yaw = 0, x = 0, y = 0, z = 0;
  Eigen::Affine3f transform() const;  // sensor to map
  static Pose from(const Eigen::Affine3f& transform);
};

struct MappingInput {
  std::int64_t stampNs = 0;
  Features features;
  bool imuAvailable = false;
  Eigen::Vector3f imuRollPitchYaw = Eigen::Vector3f::Zero();
  // Predicted pose from IMU preintegration. Only its change since the last one matters.
  std::optional<Pose> predicted;
};

struct MappingResult {
  Pose pose;                // best estimate in the map; may jump when the map is corrected
  Pose incremental;         // scan matching only, free of jumps; feeds IMU preintegration
  bool degenerate = false;  // the surroundings did not constrain every direction
  bool isKeyframe = false;
  bool matched = true;            // false: too few features, so the position is the prediction
  int corners = 0, surfaces = 0;  // features of this scan, thinned
  int weakDirections = 0;         // of 6, that the surroundings did not constrain
};

struct Keyframe {
  std::int64_t stampNs;
  Pose pose;
  MapCloud::Ptr corners, surfaces;  // in the sensor frame
};

// Two keyframes recognized as the same place at different times.
struct Loop {
  std::size_t now, before;
};

// What became of loopClosureForce.
struct ForcedClosure {
  enum How { NotAsked, TooShort, AlreadyClosed, ClearMatch, WeakMatch, PositionOnly } how = NotAsked;
  double moved = 0;  // meters the end of the path moved
};
std::string describe(const ForcedClosure& closure, const LengthUnit& unit = {1, "m", "meters"});  // empty if not asked

// Matches each scan to the map built so far and extends the map with keyframes.
class MapOptimization {
 public:
  explicit MapOptimization(const Config& config);
  ~MapOptimization();

  // Scans must arrive in time order. Returns nothing for scans it skips: those before the first
  // with IMU data, and those closer together than mappingProcessInterval.
  std::optional<MappingResult> add(const MappingInput& input);

  // Ties the end of the path to its start, taking for granted that they are the same place. Uses the scans if they
  // match at all, or else puts the last position on the first. Does nothing if a loop already joins them.
  ForcedClosure forceClosure();

  // Compares the end of the path with its start, and changes nothing.
  Misclosure misclosure() const;

  // Takes `misclosure` out of the end of the path, and out of each earlier keyframe in proportion to the distance
  // traveled (the compass rule). Only for when all scans have been added.
  void distribute(const Eigen::Vector3d& misclosure);

  // Holds keyframes to places from GPS, and corrects the whole path. Returns how far each stays from its place,
  // in multiples of its sigma, horizontally.
  std::vector<double> holdToGps(const std::vector<struct GpsPlace>& places);

  // Closing a loop corrects the poses of earlier keyframes.
  const std::vector<Keyframe>& keyframes() const;
  const std::vector<Loop>& loops() const;
  MapCloud globalMap() const;  // every keyframe's features, in the map frame

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lio_sam_offline
