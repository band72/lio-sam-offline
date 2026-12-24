#pragma once
#include <string>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Writes LAS 1.4 in full coordinates, to the millimetre, with the map's coordinate system if it has one.
// Each point's GPS time is that of its keyframe, if known. Replaces `path` only once complete.
void exportLas(const Map& map, const std::string& path);

// Writes .las, .ply or .pcd, chosen by extension. Only .las has full coordinates; the others are relative to
// Map::origin.
void exportMap(const Map& map, const std::string& path);

}  // namespace lio_sam_offline
