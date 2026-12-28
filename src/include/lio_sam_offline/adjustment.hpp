#pragma once
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// How far a landmark is from where it should be, in metres: from its surveyed coordinates, or for
// one without them, between its sightings.
struct LandmarkError {
  std::string name;
  double before;  // after only turning and shifting the whole map into place
  double after;
};

// Where a point on the vehicle was at a keyframe, by a measurement from outside such as GNSS.
struct KnownPosition {
  std::size_t keyframe;
  double time;               // seconds; positions close in time share most of their error
  Eigen::Vector3d position;  // in the map's coordinates
  Eigen::Vector3d sigma;     // one standard deviation, metres
  // If it is of a moment between two keyframes: how far the point had moved from where it was at this one, along the axes of
  // the sensor at this one.
  Eigen::Vector3d moved = Eigen::Vector3d::Zero();
};

struct Adjustment {
  Map map;  // a new map; the input is not touched
  std::vector<LandmarkError> errors;
  double largestMove = 0;             // furthest any keyframe moved relative to the unadjusted path, in metres
  std::size_t known = 0;              // known positions
  std::vector<std::size_t> rejected;  // the keyframes of those that disagree too much to have had a say
};

// Bends the path so that landmarks meet their surveyed coordinates and repeated sightings of one
// landmark meet each other, then rebuilds the map. With surveyed landmarks, the result is in survey
// coordinates (see Map::origin). The result depends only on `map`.
// Throws std::runtime_error, saying what is missing, if the landmarks cannot correct the map.
Adjustment adjust(const Map& map);
// The same, and also bends the path towards `known` positions of the point `lever` (in the lidar's axes): as far as their
// accuracy asks for, while the scans keep the shape in between. Those that contradict the rest are left out. The map
// must have its survey coordinates already. The result is a new start for later adjustments: they keep what this one did.
Adjustment adjust(const Map& map, const std::vector<KnownPosition>& known, const Eigen::Vector3d& lever);

// How to shift and turn the map into survey coordinates, as adjust() does before it bends the path. For a map that is there
// already, only its origin. Nothing if the landmarks do not say.
std::optional<Eigen::Isometry3d> surveyPlacement(const Map& map);

// A surveyed landmark that the others contradict.
struct Doubt {
  std::string name;
  double distance;  // metres between its surveyed position and where the other landmarks put it
  double expected;  // how far apart these would normally be, given the distance to other landmarks
};

// After adjusting, every landmark fits, even a mistyped one. This leaves out each in turn instead and names
// the one without which the others fit best, if where they put it is a surprise. Needs four surveyed landmarks. One bad landmark
// spoils its neighbours' figures too, so correct it and ask again.
std::optional<Doubt> doubtfulPoint(const Map& map);

// What would make the control more trustworthy, most important first.
struct Advice {
  std::string text;
  std::optional<std::size_t> keyframe;  // where to look, if it is about a place
};
std::vector<Advice> coverageAdvice(const Map& map);

}  // namespace lio_sam_offline
