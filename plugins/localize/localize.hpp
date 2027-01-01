#pragma once
// Localize: the very last step. Turns the finished, level map about the vertical, shifts it and, only if asked, scales it
// horizontally, so that points of the map get the coordinates that they must have. Never tilts it. No Qt or VTK.
#include <Eigen/Core>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/units.hpp"

namespace lio_sam_offline {

// One point as it is in the map (source) and the coordinates that it must have (target), both in full coordinates and meters.
struct LocalizePoint {
  std::string name;
  Eigen::Vector3d source, target;
  bool horizontal = true, height = true;  // what the point constrains: x and y, z, or both
  bool check = false;                     // takes no part in the solve; its residual is a fair test
};

// Map minus target after localizing, in meters. A part that the point says nothing about is 0, and its flag false.
struct LocalizeResidual {
  std::string name;
  double north = 0, east = 0, up = 0;
  bool horizontal = false, height = false, check = false;
};

struct LocalizeSolution {
  // target = scale * R(turn) * (source - from) + to, seen from above; height + rise
  double turn = 0;  // radians, counterclockwise seen from above
  double scale = 1;
  bool scaled = false;                                                           // the scale was solved for
  Eigen::Vector2d from = Eigen::Vector2d::Zero(), to = Eigen::Vector2d::Zero();  // the middles of the control points
  double rise = 0;                                                               // meters added to every height
  std::size_t horizontals = 0, heights = 0;                                      // control points that constrain each
  std::vector<LocalizeResidual> residuals;                                       // control points, then check points
  double rmsHorizontal = 0, rmsHeight = 0;                                       // of the control points
  std::vector<std::string> notes;                                                // warnings, for people

  Eigen::Vector3d apply(const Eigen::Vector3d& full) const;
  Eigen::Vector2d translation() const;  // t in target = scale * R(turn) * source + t
};

// Least squares. Takes two points that constrain x and y, three to solve for the scale, more than 1 m apart.
// Throws std::runtime_error, saying what is missing. Lengths in the messages are in `unit`.
LocalizeSolution solveLocalization(const std::vector<LocalizePoint>& points, bool scale,
                                   const LengthUnit& unit = {1, "m", "meters"});

struct LocalizeOptions {
  bool scale = false;
  bool again = false;  // localize a map that already is
  int epsg = 0;        // of the targets, if they are in a named system; 0: see planLocalization()
  // Where points are in the map, instead of where they were placed: full coordinates in meters.
  std::vector<Landmark> sources;
};

// What localizing would do, without doing it.
struct LocalizePlan {
  LocalizeSolution solution;
  std::vector<Landmark> landmarks;   // of the map, with the targets
  std::vector<std::string> targets;  // their names
  int epsg = 0;
  Units units = Units::System;
  // The targets are in other coordinates than the map: another system was named, or a point moves more than 100 m.
  bool newFrame = false;
  std::vector<std::string> dropped;  // then: surveyed points without a target, whose coordinates belong to the old ones
};

// `targets`: points with their coordinates to be (Landmark::surveyed, and what each corrects), matched to the map by name.
// Throws std::runtime_error.
LocalizePlan planLocalization(const Map& map, const std::vector<Landmark>& targets, const LocalizeOptions& options = {});
// A new map; `map` stays as it is. The caller adds it to the audit trail.
Map applyLocalization(const Map& map, const LocalizePlan& plan);

// Parameters, residuals and warnings, as printed and shown.
std::string describeLocalization(const LocalizePlan& plan, const LengthUnit& unit);

}  // namespace lio_sam_offline
