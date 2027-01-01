#pragma once
// One map from two drives over overlapping ground.
#include <string>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

struct Merged {
  Map map;                  // in the frame of the first
  double rms = 0;           // meters between the two where they overlap, after fitting
  std::size_t overlap = 0;  // points of the second, thinned, that lie on the first
};

// The second map is placed by two or more landmarks with the same names in both, or else by the survey coordinates of
// both, and then fitted to the scans of the first: turned and shifted as a whole, not bent. Adjust the result to control.
// Throws std::runtime_error if neither places it, if the two do not overlap, or if a map lacks its path.
Merged mergeMaps(const Map& first, const Map& second);

}  // namespace lio_sam_offline
