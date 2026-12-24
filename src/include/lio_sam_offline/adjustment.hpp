#pragma once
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

struct Adjustment {
  Map map;  // a new map; the input is not touched
  std::vector<LandmarkError> errors;
  double largestMove = 0;  // furthest any keyframe moved relative to the unadjusted path, in metres
};

// Bends the path so that landmarks meet their surveyed coordinates and repeated sightings of one
// landmark meet each other, then rebuilds the map. With surveyed landmarks, the result is in survey
// coordinates (see Map::origin). The result depends only on `map`.
// Throws std::runtime_error, saying what is missing, if the landmarks cannot correct the map.
Adjustment adjust(const Map& map);

}  // namespace lio_sam_offline
