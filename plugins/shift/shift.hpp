#pragma once
// How far the path moved: between before a correction and now.
#include <Eigen/Core>
#include <optional>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

enum class ShiftPart { Total, Horizontal, Height };
// Which way the line at a keyframe points: beside the path, as long as it moved, or the way that it moved.
enum class ShiftLines { Beside, Moved };

struct PathShift {
  std::vector<std::size_t> keyframe;           // of the path now. Those that were added or cannot be matched are left out
  std::vector<Eigen::Vector3d> before, after;  // meters, both in the coordinates of the map now
  std::vector<double> along;                   // meters of path now, from its start
  std::vector<double> turned;                  // degrees that the heading changed, -180 to 180, positive counterclockwise
  // Only one of the two was in survey coordinates, so that their distance means nothing. The path before is then laid with its
  // start on that of the path now: what is left is how it turned and bent.
  bool startsJoined = false;

  // Meters. Height is positive upward, the others are never negative.
  double moved(std::size_t i, ShiftPart part) const;
};

// Nothing if no two positions can be matched. Matches by number if there are as many, otherwise by time.
std::optional<PathShift> pathShift(const std::vector<TrajectoryPoint>& before, const std::optional<Eigen::Vector3d>& originBefore,
                                   const std::vector<TrajectoryPoint>& after, const std::optional<Eigen::Vector3d>& originAfter);
// Whether any node that both paths have is elsewhere, or the coordinates are.
bool pathMoved(const std::vector<TrajectoryPoint>& before, const std::optional<Eigen::Vector3d>& originBefore,
               const std::vector<TrajectoryPoint>& after, const std::optional<Eigen::Vector3d>& originAfter);

struct ShiftSummary {
  double largest = 0;         // meters, with its sign
  std::size_t largestAt = 0;  // index into the PathShift
  double mean = 0, rms = 0;
  double turned = 0;  // the largest change of heading, in degrees with its sign
};
ShiftSummary summarize(const PathShift& shift, ShiftPart part);

// How many times larger to draw the movement so that it can be seen beside a path of this size: 1, 2, 5, 10 … 1000.
int enlargementFor(const PathShift& shift);

// Where position i is drawn when `progress` (0 to 1) of the movement is done. Now, the path is drawn where it is.
Eigen::Vector3d drawnAt(const PathShift& shift, std::size_t i, double enlarged, double progress);

// Level and square to the path at position i, to its left as one travels. Of length 1.
Eigen::Vector3d besideAt(const PathShift& shift, std::size_t i);

// Red, green and blue from 0 to 1. `share` is the movement as a part of the largest, from 0 to 1: blue, cyan, green, yellow, red.
// For heights from -1 to 1: blue is down, gray unmoved, red up.
Eigen::Vector3d shiftColor(ShiftPart part, double share);

}  // namespace lio_sam_offline
