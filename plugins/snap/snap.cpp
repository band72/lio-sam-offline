#include "shapes.hpp"
#include "snap.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <random>
#include <unordered_map>

namespace lio_sam_offline {

using shapes::Cell;
using shapes::Circle;
using shapes::Line;

namespace {

using P = Eigen::Vector2d;

// Meters, unless noted. Only this height above the ground is looked at: below are curbs and plants, above treetops and eaves.
constexpr float kLowest = 0.5f, kHighest = 2.5f;
constexpr double kCell = 0.05;                       // points are averaged in squares of this size
constexpr double kLargest = 3, kThin = 0.6;          // radius of a tank; width of a pole
constexpr double kNearLine = 0.06, kOfLine = 0.08;   // of a wall's points from its middle
constexpr double kNoisy = 0.15;                      // the same in a bad recording
constexpr double kRun = 0.6, kStep = 0.1;            // of wall that must be there next to a corner
constexpr std::size_t kFewest = 8, kMostWalls = 12;  // squares; walls

// What stands within `radius` of `at`.
std::vector<Cell> standing(const P& at, double radius, const MapCloud& cloud, const std::function<bool(std::size_t)>& shown) {
  std::vector<std::size_t> near;
  std::vector<float> heights;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const double dx = cloud[i].x - at.x(), dy = cloud[i].y - at.y();
    if (!(dx * dx + dy * dy <= radius * radius) || !shown(i)) continue;
    near.push_back(i);
    heights.push_back(cloud[i].z);
  }
  const float ground = shapes::groundOf(std::move(heights));
  std::map<std::pair<int, int>, Cell> cells;  // in order, so that the result does not depend on the computer
  for (const std::size_t i : near) {
    if (cloud[i].z < ground + kLowest || cloud[i].z > ground + kHighest) continue;
    const P p(cloud[i].x, cloud[i].y);
    const P square = ((p - at) / kCell).array().floor();
    auto& c = cells.try_emplace({int(square.x()), int(square.y())}, Cell{P(0, 0), 0}).first->second;
    c.at += p - at;
    c.points += 1;
  }
  std::vector<Cell> out;
  for (auto& [key, c] : cells) out.push_back({at + c.at / c.points, c.points});
  return out;
}

}  // namespace

namespace shapes {

using P = Eigen::Vector2d;

// Those that touch, or nearly.
std::vector<std::vector<Cell>> groupsOf(const std::vector<Cell>& cells) {
  constexpr double kGap = 0.16;
  const auto key = [](double x, double y) {
    return std::int64_t(std::uint64_t(std::int64_t(std::floor(x / kGap))) << 32) ^
           std::int64_t(std::uint32_t(std::int32_t(std::floor(y / kGap))));
  };
  std::unordered_map<std::int64_t, std::vector<std::size_t>> squares;
  for (std::size_t i = 0; i < cells.size(); ++i) squares[key(cells[i].at.x(), cells[i].at.y())].push_back(i);
  std::vector<bool> seen(cells.size(), false);
  std::vector<std::vector<Cell>> out;
  for (std::size_t first = 0; first < cells.size(); ++first) {
    if (seen[first]) continue;
    seen[first] = true;
    std::vector<std::size_t> group{first};
    for (std::size_t g = 0; g < group.size(); ++g) {
      const P at = cells[group[g]].at;
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy) {
          const auto there = squares.find(key(at.x() + dx * kGap, at.y() + dy * kGap));
          if (there == squares.end()) continue;
          for (const std::size_t j : there->second)
            if (!seen[j] && (cells[j].at - at).norm() <= kGap) seen[j] = true, group.push_back(j);
        }
    }
    out.emplace_back();
    for (const std::size_t i : group) out.back().push_back(cells[i]);
  }
  return out;
}

}  // namespace shapes

namespace {

// Through the middle of them, along their longest way. `flatness`: 0 for a straight line, 1 if as wide as long.
Line lineThrough(const std::vector<Cell>& cells, double* flatness = nullptr) {
  P middle(0, 0);
  double sum = 0;
  for (const auto& c : cells) middle += c.points * c.at, sum += c.points;
  middle /= sum;
  Eigen::Matrix2d spread = Eigen::Matrix2d::Zero();
  for (const auto& c : cells) spread += c.points * (c.at - middle) * (c.at - middle).transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> axes(spread);
  if (flatness) *flatness = std::sqrt(std::max(0.0, axes.eigenvalues()[0]) / std::max(1e-12, axes.eigenvalues()[1]));
  return {middle, axes.eigenvectors().col(1)};
}

}  // namespace

namespace shapes {

// Something round, of which at least half was seen; or something thin that stands alone, whatever its shape.
std::optional<Circle> circleOf(const std::vector<Cell>& group) {
  P low = group[0].at, high = low;
  double points = 0;
  for (const auto& c : group) low = low.cwiseMin(c.at), high = high.cwiseMax(c.at), points += c.points;
  const double size = (high - low).maxCoeff();
  if (points < double(kFewest) || size > 2 * kLargest + 0.3) return std::nullopt;

  // Least squares for x² + y² = 2ax + 2by + c, from the middle to keep the numbers small.
  const P middle = (low + high) / 2;
  Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
  Eigen::Vector3d b = Eigen::Vector3d::Zero();
  for (const auto& c : group) {
    const P p = c.at - middle;
    const Eigen::Vector3d row(2 * p.x(), 2 * p.y(), 1);
    a += row * row.transpose();
    b += row * p.squaredNorm();
  }
  const Eigen::Vector3d x = a.ldlt().solve(b);
  const Circle circle{middle + x.head<2>(), std::sqrt(std::max(0.0, x.z() + x.head<2>().squaredNorm()))};
  double squares = 0;
  bool seen[36] = {};  // 10 degrees each
  for (const auto& c : group) {
    const P p = c.at - circle.center;
    squares += std::pow(p.norm() - circle.radius, 2);
    seen[std::clamp(int((std::atan2(p.y(), p.x()) + M_PI) * 18 / M_PI), 0, 35)] = true;
  }
  const double off = std::sqrt(squares / double(group.size()));
  const double least = size <= kThin ? 12 : 17;  // directions; a thin one has too few squares to fill them
  const bool round = double(std::count(seen, seen + 36, true)) >= std::min(least, double(group.size()) * 0.7);
  const double loose = size <= kThin ? 0.03 : 0.05;
  if (round && std::isfinite(off) && off <= loose && circle.radius <= (size <= kThin ? size : kLargest)) return circle;

  double flatness = 0;
  lineThrough(group, &flatness);
  if (size > kThin || (size > 0.25 && flatness < 0.25)) return std::nullopt;  // a piece of wall
  return Circle{middle, size / 2};
}

}  // namespace shapes

namespace {

// The line again, through what lies within `near` of it. Then closer, as far as the noise of the wall allows.
Line settled(Line line, const std::vector<Cell>& cells, double near) {
  for (int i = 0; i < 6; ++i) {
    std::vector<Cell> of;
    std::copy_if(cells.begin(), cells.end(), std::back_inserter(of), [&](const Cell& c) { return line.off(c.at) <= near; });
    if (of.size() < kFewest) break;
    line = lineThrough(of);
    double squares = 0, points = 0;
    for (const auto& c : of) squares += c.points * std::pow(line.off(c.at), 2), points += c.points;
    near = std::clamp(2.5 * std::sqrt(squares / points), kNearLine, kNoisy);
  }
  return line;
}

}  // namespace

namespace shapes {

P crossing(const Line& a, const Line& b) {
  const P between = b.at - a.at;
  return a.at + a.along * (between.x() * b.along.y() - between.y() * b.along.x()) /
                    (a.along.x() * b.along.y() - a.along.y() * b.along.x());
}

std::vector<Line> wallsIn(std::vector<Cell> left) {
  std::vector<Line> out;
  std::mt19937 random(1);  // the same every time
  while (left.size() >= kFewest && out.size() < kMostWalls) {
    std::optional<Line> best;
    double most = 0;
    for (int attempt = 0; attempt < 300; ++attempt) {
      const P a = left[random() % left.size()].at, b = left[random() % left.size()].at;
      if ((b - a).norm() < 0.3) continue;
      const Line line{a, (b - a).normalized()};
      double count = 0;
      for (const auto& c : left) count += line.off(c.at) <= kNearLine / 2;
      if (count > most) most = count, best = line;
    }
    if (!best || most < double(kFewest)) break;
    best = settled(*best, left, kNoisy);
    const std::size_t before = left.size();
    left.erase(std::remove_if(left.begin(), left.end(), [&](const Cell& c) { return best->off(c.at) <= kOfLine; }), left.end());
    if (left.size() == before) break;
    out.push_back(*best);
  }
  return out;
}

}  // namespace shapes

namespace {

// Whether the wall on this line reaches `at`, from either side.
bool reaches(const Line& line, const P& at, const std::vector<Cell>& cells) {
  constexpr int kSteps = int(kRun / kStep + 0.5);
  bool filled[2][kSteps] = {};
  for (const auto& c : cells) {
    if (line.off(c.at) > kOfLine) continue;
    const double s = (c.at - at).dot(line.along);
    if (const int step = int(std::abs(s) / kStep); step < kSteps) filled[s > 0][step] = true;
  }
  return std::any_of(filled, filled + 2, [](const bool(&side)[kSteps]) {
    return std::count(side, side + kSteps, true) >= kSteps - 2 && (side[0] || side[1]);
  });
}

}  // namespace

std::optional<Snap> snapTo(const Eigen::Vector2d& at, double reach, const std::vector<Eigen::Vector2d>& marks,
                           const MapCloud& cloud, const std::function<bool(std::size_t)>& shown) {
  std::optional<Snap> best;
  double nearest = reach;
  const auto offer = [&](const P& place, SnapKind kind, double distance) {
    if (distance <= nearest) nearest = distance, best = Snap{place, kind};
  };
  for (const auto& m : marks) offer(m, SnapKind::Mark, (m - at).norm());
  if (cloud.empty()) return best;

  // Far enough to see the whole of a tank, and the walls beside a corner.
  const auto cells = standing(at, reach + 2 * kLargest, cloud, shown);
  std::vector<Cell> flat;
  for (const auto& group : groupsOf(cells)) {
    const auto circle = circleOf(group);
    if (!circle) {
      flat.insert(flat.end(), group.begin(), group.end());
      continue;
    }
    // Pointing at its rim means it as well.
    const double distance = (circle->center - at).norm();
    offer(circle->center, SnapKind::Center, std::min(distance, std::abs(distance - circle->radius)));
  }
  flat.erase(std::remove_if(flat.begin(), flat.end(), [&](const Cell& c) { return (c.at - at).norm() > reach + 2 * kRun; }),
             flat.end());
  const auto walls = wallsIn(flat);
  for (std::size_t i = 0; i < walls.size(); ++i)
    for (std::size_t j = i + 1; j < walls.size(); ++j) {
      const P &u = walls[i].along, &v = walls[j].along;
      if (std::abs(u.x() * v.y() - u.y() * v.x()) < 0.5) continue;  // 30 degrees
      const P first = crossing(walls[i], walls[j]);
      if ((first - at).norm() > reach + kNoisy || !reaches(walls[i], first, flat) || !reaches(walls[j], first, flat)) continue;
      // Once more without the corner itself, where each wall has points of the other.
      std::vector<Cell> clear;
      std::copy_if(flat.begin(), flat.end(), std::back_inserter(clear),
                   [&](const Cell& c) { return (c.at - first).norm() > 0.2; });
      const P corner = crossing(settled(walls[i], clear, kNearLine), settled(walls[j], clear, kNearLine));
      if ((corner - first).norm() <= kNoisy) offer(corner, SnapKind::Corner, (corner - at).norm());
    }
  if (best) return best;

  for (const auto& c : flat) offer(c.at, SnapKind::Wall, (c.at - at).norm());
  if (!best) return best;
  for (const auto& w : walls)  // its middle rather than one of its points
    if (w.off(best->at) <= kOfLine) {
      const P foot = w.at + w.along * (at - w.at).dot(w.along);
      if ((foot - best->at).norm() <= 2 * kOfLine) best->at = foot;
      break;
    }
  return best;
}

}  // namespace lio_sam_offline
