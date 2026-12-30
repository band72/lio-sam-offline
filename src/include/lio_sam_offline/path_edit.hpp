#pragma once
#include <cstddef>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Keyframes between two ends, both included. The ends may be in either order.
struct Stretch {
  std::size_t a, b;
  std::size_t first() const { return a < b ? a : b; }
  std::size_t last() const { return a < b ? b : a; }
};

// A shift, and a turn about the middle of the stretch, both along the map's axes.
struct PathChange {
  Eigen::Vector3d shift = Eigen::Vector3d::Zero();  // metres
  Eigen::Vector3d turn = Eigen::Vector3d::Zero();   // axis times angle in radians
  // Only what can be seen from above: x, y and heading.
  PathChange flat() const { return {{shift.x(), shift.y(), 0}, {0, 0, turn.z()}}; }
};

// The point a stretch turns about: the average of its positions.
Eigen::Vector3d middleOf(const Map& map, const Stretch& stretch);

// The path after a change that applies fully to the stretch and fades to nothing over `fade` metres of
// path on each side. The one from moveStretch(), without the cost of moving the points.
std::vector<TrajectoryPoint> movedPath(const Map& map, const Stretch& stretch, const PathChange& change, double fade);

// The map with its points moved along to this path of as many keyframes. A later Adjust starts from it.
Map withPath(const Map& map, std::vector<TrajectoryPoint> path);
// Notes in a rebuilt map that its path no longer has the shape of `before`, which has a pose for each keyframe.
// Moving the whole path does not change its shape.
void noteBent(Map& map, const std::vector<TrajectoryPoint>& before);

// Both return a new map and leave the input alone. They throw std::runtime_error if the map does not
// record its scans or the stretch is not on the path.
Map moveStretch(const Map& map, const Stretch& stretch, const PathChange& change, double fade);
// Takes out what is shorter than about `metres` of path, such as jitter, and keeps bends that are longer. Nothing changes
// at the ends of the stretch.
Map smoothStretch(const Map& map, const Stretch& stretch, double metres);
// Removes the keyframes, their points and what they saw of landmarks. At least two keyframes must remain.
Map deleteStretch(const Map& map, const Stretch& stretch);

// Height of every map point above the path position it was seen from. Empty if the map does not record its scans.
std::vector<float> heightsAbovePath(const Map& map);

// Moves each keyframe's points by that keyframe's entry. The cloud is replaced, not changed in place.
void movePoints(Map& map, const std::vector<Eigen::Isometry3d>& moves);

}  // namespace lio_sam_offline
