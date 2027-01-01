#pragma once
// How good a trajectory is: against a reference, and by itself.
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "track.hpp"

namespace lio_sam_offline {

// The path at one keyframe minus the reference at that moment, in meters and radians.
struct Difference {
  std::size_t keyframe;
  double time, distance;   // `distance` along the path from its start
  Eigen::Vector3d offset;  // east, north, up
  double along, across;    // the horizontal part: ahead of the reference, and to the left of it
  double heading;          // counter-clockwise; NaN if the reference has none
  double horizontal() const { return offset.head<2>().norm(); }
};

struct Spread {
  double mean = 0, median = 0, rmse = 0, within95 = 0, largest = 0;  // the last three without regard to the sign
};
Spread spreadOf(const std::vector<double>& values);

struct Comparison {
  std::vector<Difference> at;  // one for each keyframe with a reference
  // The path was first turned (heading only) and shifted onto the reference, so this compares shapes, not places.
  bool fitted = false;
  Spread horizontal, east, north, height, along, across, heading;
  // How much the difference changes from one place to another, over so many meters of path.
  struct Drift {
    double meters;
    Spread change;  // in 3D
  };
  std::vector<Drift> drift;
};
struct CompareOptions {
  Eigen::Vector3d lever = Eigen::Vector3d::Zero();  // the point the reference is of, such as the antenna, in the lidar's axes
  bool fit = false;                                 // even if both are in the same place
};
// Throws std::runtime_error if fewer than 3 keyframes have a reference.
Comparison compare(const Map& map, const Reference& reference, const CompareOptions& options = {});
void writeDifferences(const Map& map, const Comparison& comparison, const std::string& path);  // as CSV, in the map's units

// The difference between the clocks of the map and of a track, found by comparing the shapes of both.
struct TimeOffset {
  double seconds;        // to add to the track's times
  double before, after;  // typical distance between the paths without and with it, in meters
  bool certain;          // false if another offset fits about as well, as on a straight road at constant speed
};
// Looks up to `range` seconds each way. `track` as read from its file. Throws like referenceFor().
TimeOffset findTimeOffset(const Map& map, const Track& track, const Eigen::Vector3d& lever = Eigen::Vector3d::Zero(),
                          double range = 40);

struct CorrectOptions {
  Eigen::Vector3d lever = Eigen::Vector3d::Zero();
  double timeOffset = 0;  // seconds to add to the reference's times
  double sigma = 0;       // meters in each direction; 0: as the reference says, or usual for its kind of solution
  int epsg = 0;           // for a map without coordinates; 0: that of its control points, or the UTM zone
};
struct Corrected {
  Map map;
  std::size_t used = 0, rejected = 0;  // reference positions
  // Where the rejected ones are: first and last keyframe of each such stretch.
  std::vector<std::pair<std::size_t, std::size_t>> leftOut;
  double largestMove = 0;  // meters
  double sigma = 0;        // typical accuracy that the reference was given, in meters
  bool placed = false;     // the map had no coordinates before
};
// Bends the path to a more accurate trajectory, such as post-processed GNSS/INS, and tells how accurate each keyframe is
// then. Surveyed landmarks count as well. Throws std::runtime_error, saying why, if the two do not fit together.
Corrected correct(const Map& map, const Track& reference, const CorrectOptions& options = {});
std::string describe(const Corrected& result);  // for the audit trail, in the map's unit

// Something about the path itself that deserves a look.
struct Finding {
  std::string text;
  std::size_t first, last;  // keyframes
};
std::vector<Finding> checkPath(const Map& map);

}  // namespace lio_sam_offline
