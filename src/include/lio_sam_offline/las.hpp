#pragma once
#include <cstddef>
#include <limits>
#include <optional>
#include <string>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Elevations are z in full coordinates and the map's units, to a thousandth. Both ends belong to the range.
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
// For the audit trail: the coordinate system and units of what is exported, and which points clip() left.
std::string describeFrame(const Map& map);
std::string describePoints(const Map& map, const Map& clipped, const ElevationFilter& filter);

// Writes LAS 1.4 in full coordinates and the map's units, to a thousandth, with the map's coordinate system if it has one.
// Each point's GPS time is that of its keyframe, if known. Replaces `path` only once complete.
void exportLas(const Map& map, const std::string& path);

// Writes .las, .ply or .pcd, chosen by extension. Only .las has full coordinates; the others are relative to
// shiftOf(). All are in the map's units.
std::optional<Eigen::Vector3d> shiftOf(const Map& map);  // what to add to .ply and .pcd coordinates; none if nothing
void exportMap(const Map& map, const std::string& path);

}  // namespace lio_sam_offline
