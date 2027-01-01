#pragma once
#include "snap.hpp"

namespace lio_sam_offline {

// A building corner or the center of something round, as a place for a landmark.
struct SnappedLandmark {
  SnapKind kind;       // Corner or Center
  Eigen::Vector3d at;  // meters, in the map's own frame, at the foot of the object, where it would be surveyed
  Sighting seen;       // the same place, from the nearest scan that saw it
};

// The one within `reach` meters of `at`, seen from above. A path that comes by twice can show an object twice, a little apart:
// then this is the one pointed at, not one between them. Nothing near a plain wall, on open ground, or if the map does not record
// which scan each point came from.
std::optional<SnappedLandmark> snapLandmark(const Map& map, const Eigen::Vector2d& at, double reach,
                                            const std::function<bool(std::size_t)>& shown);

}  // namespace lio_sam_offline
