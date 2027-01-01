#pragma once
// How far the scans are from the surveyed points, and where along the path.
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// One pass by a surveyed point. Errors are where the map shows the point minus where it was surveyed: east, north and up in
// meters, with 0 for a height that was not surveyed.
struct PointError {
  std::string name;
  bool check, hasHeight;
  bool horizontal = true, vertical = true;  // which parts count: see Landmark
  std::string use;                          // see useOf()
  bool shaped;               // it helped to bend or place the path, now or earlier, so its error is no fair test of the map
  std::size_t pass, passes;  // 1 for the first time that the point was seen, of so many
  std::size_t keyframe;
  double time;                  // seconds, as in the trajectory
  double sinceStart, distance;  // seconds and meters along the path from its start
  double range;                 // meters from the scanner to the point
  Eigen::Vector3d error;
  double ahead, left;  // its horizontal part, seen in the direction of travel. 0 if the path never moves
  // With the map only turned and shifted into place, before Adjust bent it. Empty if it did not. This is the error of the path
  // itself, unless something else had bent that before: see Map::history.
  std::optional<Eigen::Vector3d> before;

  bool countsHeight() const { return hasHeight && vertical; }
};
// In order along the path. Empty for a map without survey coordinates.
std::vector<PointError> pointErrors(const Map& map);
void writePointErrors(const Map& map, const std::string& path);  // as CSV, in the map's units

// The stretch over which the horizontal or the height error grows most, getting larger from each point to the next. Only if
// so many points in a row are unlikely to do so by chance, among as many points as there are.
// Before Adjust, if that is known. Drift looks like this.
struct Growth {
  std::size_t first, last;  // in `errors`
  double from, to;          // meters
  bool height;              // of the height error, not the horizontal one
};
std::optional<Growth> growingError(const std::vector<PointError>& errors);

}  // namespace lio_sam_offline
