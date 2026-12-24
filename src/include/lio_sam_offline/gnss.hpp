#pragma once
#include <vector>

#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// East/north/up metres from the first valid fix. Entries without a fix are dropped.
// Meant for display over survey-sized areas, not for georeferencing.
std::vector<TrajectoryPoint> toLocalTrack(const std::vector<GnssFix>& fixes);

// Turns (heading only) and shifts `track` to best match `trajectory` at equal times.
// Returns an empty track if fewer than 3 points overlap in time.
std::vector<TrajectoryPoint> fitTrack(const std::vector<TrajectoryPoint>& track,
                                      const std::vector<TrajectoryPoint>& trajectory);

}  // namespace lio_sam_offline
