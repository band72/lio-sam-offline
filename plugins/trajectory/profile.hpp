#pragma once
// The heights along the path, and changing them by hand at a few grips.
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Where the path would have to be at one pass by a surveyed point, for that point to be at its surveyed height.
struct ControlHeight {
  std::string name;
  std::size_t keyframe;
  double height;  // of the path, in the map's coordinates
  bool control;   // false: a check point, or one whose height Adjust leaves alone. Setting the path to it would spoil the check
};
// Of all passes by points with a surveyed height. Empty if the map is not in survey coordinates.
std::vector<ControlHeight> controlHeights(const Map& map);

// Keyframes to put grips at, in order: both ends, `control`, and more between them so that none are far apart.
std::vector<std::size_t> usualGrips(const std::vector<TrajectoryPoint>& path, const std::vector<std::size_t>& control);

// How much each keyframe rises when the one at `grip` is raised by `metres`: smoothly less until the grips beside it, which stay.
// Beyond the first and the last grip, the path moves as they do. `grips` in order. Throws std::runtime_error if `grip` is not
// one of them.
std::vector<double> riseOf(const std::vector<TrajectoryPoint>& path, const std::vector<std::size_t>& grips, std::size_t grip,
                           double metres);

// Raises each keyframe with its points; nothing else about it changes. `setTo`: the landmark whose surveyed height decided it,
// which then no longer is an independent check. Throws std::runtime_error if the map does not record its scans.
Map raiseHeights(const Map& map, const std::vector<double>& rise, const std::string& setTo = "");

// The loop whose two ends this moves apart most, if it is noticeable: walls and floors there become double.
struct LoopApart {
  LoopLink loop;
  double metres;
};
std::optional<LoopApart> loopApart(const Map& map, const std::vector<double>& rise);

}  // namespace lio_sam_offline
