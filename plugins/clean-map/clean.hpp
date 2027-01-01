#pragma once
// Takes out of a map what is not part of the place: the recording vehicle itself, and what moved.
#include <array>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

struct CleanOptions {
  // A box in the scanner's frame, xmin xmax ymin ymax zmin zmax, meters: what is in it is the vehicle. All 0: none.
  std::array<double, 6> selfBox{};
  bool moving = true;  // remove what other positions of the path see through
};

struct Cleaned {
  Map map;
  std::size_t removed = 0;  // points
};

// A thing is taken to have moved if scans made at other times, from nearby, mostly see past where it was. What stood
// still while the recording was made, such as a parked car, cannot be told from a building and stays.
// Throws std::runtime_error if the map does not record which position each point was seen from.
Cleaned cleanMap(const Map& map, const CleanOptions& options);

template <class Box>
bool inBox(const Box& b, double x, double y, double z) {
  return b[0] < b[1] && x >= b[0] && x <= b[1] && y >= b[2] && y <= b[3] && z >= b[4] && z <= b[5];
}

}  // namespace lio_sam_offline
