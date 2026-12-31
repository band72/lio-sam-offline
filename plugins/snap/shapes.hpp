#pragma once
#include <Eigen/Core>
#include <functional>
#include <optional>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

// What snapping is made of, for others that look for walls and round things.
namespace lio_sam_offline::shapes {

struct Cell {
  Eigen::Vector2d at;
  double points;
};
struct Line {
  Eigen::Vector2d at, along;
  double off(const Eigen::Vector2d& p) const { return std::abs(along.x() * (p.y() - at.y()) - along.y() * (p.x() - at.x())); }
};
struct Circle {
  Eigen::Vector2d centre;
  double radius;
};

// Those that touch, or nearly.
std::vector<std::vector<Cell>> groupsOf(const std::vector<Cell>& cells);
// Something round, of which at least half was seen; or something thin that stands alone, whatever its shape.
std::optional<Circle> circleOf(const std::vector<Cell>& group);
// Straight walls among the cells, at most 12, the best first.
std::vector<Line> wallsIn(std::vector<Cell> cells);
Eigen::Vector2d crossing(const Line& a, const Line& b);

}  // namespace lio_sam_offline::shapes
