#pragma once
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Edges and lines of what stands in a map, for measuring: only what the points support, nothing guessed.
// The foot of a wall, where its scan ends, where two meet, a pole, and a piece of the 0.5 m grid on a wall, which is not a
// feature of it.
enum class SegmentKind { Ground, Top, Corner, Pole, Grid };

struct Segment {
  Eigen::Vector3d a, b;  // metres, in the map's own frame
  SegmentKind kind;
};

std::vector<Segment> linesOf(const MapCloud& cloud);

// PLY with `element edge`, in full coordinates: `origin` is added; all given in metres and written in `units`. Throws
// std::runtime_error if it cannot be written.
void writeLines(const std::vector<Segment>& lines, const Eigen::Vector3d& origin, int epsg, const std::string& path,
                Units units = Units::System);

// The first `count` points of `cloud` as PLY, in full coordinates.
void writePoints(const MapCloud& cloud, std::size_t count, const Eigen::Vector3d& origin, int epsg, const std::string& path,
                 Units units = Units::System);

}  // namespace lio_sam_offline
