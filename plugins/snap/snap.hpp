#pragma once
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Finds what someone means by pointing at a map from above: the corner of a building or the middle of something round, rather
// than whichever point happens to be nearest.

enum class SnapKind { Mark, Corner, Centre, Wall, Node, Point };

struct Snap {
  Eigen::Vector2d at;  // metres, in the map's own frame
  SnapKind kind;
  std::string name{};  // shown in place of the kind's, if given
  double height = 0;   // metres; only where the view is not from above
};

// The nearest within `reach` metres of `at`:
// - one of `marks`, such as placed landmarks;
// - a corner: where two walls meet, at 30 degrees or more;
// - a centre: of a pole, trunk, column or tank up to 6 m across, of which at least half the way round was scanned.
// Without these, the nearest point of anything that stands there. Nothing on open ground.
// Only points for which `shown` is true count. What hangs above, such as a treetop over its trunk, does not disturb.
std::optional<Snap> snapTo(const Eigen::Vector2d& at, double reach, const std::vector<Eigen::Vector2d>& marks,
                           const MapCloud& cloud, const std::function<bool(std::size_t)>& shown);

}  // namespace lio_sam_offline
