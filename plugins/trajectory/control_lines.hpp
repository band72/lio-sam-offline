#pragma once
// A drawing of what ties the path to the control points.
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// What Adjust does with the point at the end of a tie: it pulls the path to it, it ignores it so that it tests the map, or
// neither, as the point was not surveyed.
enum class TieRole { None, Control, Check };

// One pass by a landmark, for drawing on the map itself. Everything is in the map's coordinates.
struct ControlTie {
  std::string name;
  std::size_t keyframe;
  Eigen::Vector3d local;                   // the point as the scanner saw it
  std::optional<Eigen::Vector3d> control;  // where it was surveyed, if that can be told; without a height, at the map's
  bool check;
  TieRole role;
};
std::vector<ControlTie> controlTies(const Map& map);

struct ControlLines {
  std::size_t leads = 0;        // one per pass by a landmark
  std::size_t differences = 0;  // of those, the ones to a surveyed position. None if Adjust could not work with these landmarks
  std::size_t loops = 0;
  bool preview = false;  // the map was not in survey coordinates yet: see below
};

// Writes a DXF in full coordinates and the map's units, with these layers. Those of what Adjust started from, with
// _BEFORE, are only there if it bent the path.
//   TRAJECTORY, TRAJECTORY_BEFORE     the path through the keyframes: consecutive poses of the factor graph
//   LOOP_CLOSURES                     between keyframes that loop closure matched to each other
//   CONTROL, CHECK                    surveyed points, with their names
//   LANDMARKS                         where the map shows the landmarks that were not surveyed, with their names
//   LEAD_LINES, LEAD_LINES_BEFORE     from where the scanner was to where the map shows the point: the sightings that Adjust uses
//   DIFFERENCES, DIFFERENCES_BEFORE   from there to the surveyed point: the correction still needed, with its size
// A point without a surveyed height is drawn at the height that the map gives it.
// If the map is not in survey coordinates yet, it is drawn shifted and turned into place as Adjust would do first, so that
// DIFFERENCES is what Adjust is going to correct. The map itself stays as it is.
// Throws std::runtime_error if there is neither a landmark placed in the map nor a loop.
ControlLines writeControlLines(const Map& map, const std::string& path);

}  // namespace lio_sam_offline
