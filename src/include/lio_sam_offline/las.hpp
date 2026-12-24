#pragma once
#include <cstddef>
#include <limits>
#include <optional>
#include <string>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Elevations are z in full coordinates, to the millimetre. Both ends belong to the range.
struct ElevationRange {
  double low = -std::numeric_limits<double>::infinity(), high = std::numeric_limits<double>::infinity();
};
struct ElevationFilter {
  std::optional<ElevationRange> only, without;  // `without` is taken out of `only`
};
ElevationRange elevationsOf(const Map& map);  // lowest and highest; the map must have points
std::size_t pointsLeft(const Map& map, const ElevationFilter& filter);

// The map with only the points `filter` leaves, for export. Points still belong to the right keyframe. Throws
// std::runtime_error if none are left or a range is upside down.
Map clip(const Map& map, const ElevationFilter& filter);

// Writes LAS 1.4 in full coordinates, to the millimetre, with the map's coordinate system if it has one.
// Each point's GPS time is that of its keyframe, if known. Replaces `path` only once complete.
void exportLas(const Map& map, const std::string& path);

// Writes .las, .ply or .pcd, chosen by extension. Only .las has full coordinates; the others are relative to
// Map::origin.
void exportMap(const Map& map, const std::string& path);

}  // namespace lio_sam_offline
