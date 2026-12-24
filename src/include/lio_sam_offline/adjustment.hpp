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

// A surveyed landmark that the others contradict.
struct Doubt {
  std::string name;
  double distance;  // metres between its surveyed position and where the other landmarks put it
  double expected;  // how far apart these would normally be, given the distance to other landmarks
};

// After adjusting, every landmark fits, even a mistyped one. This leaves out each in turn instead and names
// the most surprising one, if any is. Needs four surveyed landmarks. One bad landmark spoils its neighbours'
// figures too, so correct it and ask again.
std::optional<Doubt> doubtfulPoint(const Map& map);

// What would make the control more trustworthy, most important first.
struct Advice {
  std::string text;
  std::optional<std::size_t> keyframe;  // where to look, if it is about a place
};
std::vector<Advice> coverageAdvice(const Map& map);

}  // namespace lio_sam_offline
