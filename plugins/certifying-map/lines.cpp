#include "lines.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

#include "shapes.hpp"

namespace lio_sam_offline {
namespace {

using P = Eigen::Vector2d;
using shapes::Cell;

// Meters.
constexpr float kLowest = 0.5f, kHighest = 2.5f;                      // what stands, as for snapping
constexpr float kRoof = 40;                                           // nothing above this belongs to a wall
constexpr double kCell = 0.05, kGround = 2, kTile = 10, kMargin = 2;  // tiles overlap, so that a wall is not cut short at an edge
constexpr double kOfWall = 0.08, kGap = 0.5, kShortest = 1, kFilled = 0.7;
constexpr double kBeside = 0.5, kMostBeside = 1.5;  // a wall is thin: not many points beside it
constexpr double kGrid = 0.5;                       // the spacing of the grid on a wall; half of it must hold a point

using Key = std::pair<int, int>;
Key keyOf(double x, double y, double size) { return {int(std::floor(x / size)), int(std::floor(y / size))}; }

struct Column {  // of the points in one cell
  P sum{0, 0};
  double points = 0;
  float top = -std::numeric_limits<float>::infinity();
};

struct Wall {
  P a, b;
  double rise;  // how high above the ground its scan reaches
};

double median(std::vector<double> v) {
  std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(v.size() / 2), v.end());
  return v[v.size() / 2];
}

// Whether there is far more beside this stretch than on it, as in a bush or a heap: a line through that is no wall.
bool buried(const shapes::Line& line, double from, double to, const std::vector<Cell>& all) {
  double on = 0, beside = 0;
  for (const auto& c : all) {
    const double s = (c.at - line.at).dot(line.along), off = line.off(c.at);
    if (s < from + 0.2 || s > to - 0.2 || off > kBeside) continue;
    (off <= kOfWall ? on : beside) += 1;
  }
  return beside > kMostBeside * on;
}

// The stretches of a line on which there really are cells.
void runsOf(const shapes::Line& line, const std::vector<Cell>& cells, const std::vector<double>& rises,
            const std::vector<Cell>& all, std::vector<Wall>& out) {
  std::vector<std::pair<double, double>> on;  // along the line, and the rise there
  for (std::size_t i = 0; i < cells.size(); ++i)
    if (line.off(cells[i].at) <= kOfWall) on.emplace_back((cells[i].at - line.at).dot(line.along), rises[i]);
  std::sort(on.begin(), on.end());
  for (std::size_t first = 0, i = 1; i <= on.size(); ++i) {
    if (i < on.size() && on[i].first - on[i - 1].first <= kGap) continue;
    const double from = on[first].first, to = on[i - 1].first;
    if (to - from >= kShortest) {
      std::vector<bool> filled(std::size_t((to - from) / 0.1) + 1, false);
      std::vector<double> high;
      for (std::size_t k = first; k < i; ++k)
        filled[std::size_t((on[k].first - from) / 0.1)] = true, high.push_back(on[k].second);
      if (double(std::count(filled.begin(), filled.end(), true)) >= kFilled * double(filled.size()) &&
          !buried(line, from, to, all))
        out.push_back({line.at + from * line.along, line.at + to * line.along, median(high)});
    }
    first = i;
  }
}

// Stretches of one wall that were cut by the tiles.
void join(std::vector<Wall>& walls) {
  for (bool joined = true; joined;) {
    joined = false;
    for (std::size_t i = 0; i < walls.size() && !joined; ++i)
      for (std::size_t j = i + 1; j < walls.size(); ++j) {
        Wall& u = walls[i];
        const Wall& v = walls[j];
        const P along = (u.b - u.a).normalized();
        const auto off = [&](const P& p) { return std::abs(along.x() * (p.y() - u.a.y()) - along.y() * (p.x() - u.a.x())); };
        const double from = std::min((v.a - u.a).dot(along), (v.b - u.a).dot(along)),
                     to = std::max((v.a - u.a).dot(along), (v.b - u.a).dot(along)), length = (u.b - u.a).norm();
        if (off(v.a) > 2 * kOfWall || off(v.b) > 2 * kOfWall || from > length + kGap || to < -kGap) continue;
        const P a = u.a + std::min(0.0, from) * along, b = u.a + std::max(length, to) * along;
        u = {a, b, std::max(u.rise, v.rise)};
        walls.erase(walls.begin() + std::ptrdiff_t(j));
        joined = true;
        break;
      }
  }
}

// The places of the grid along a length: every half meter, and the far end.
std::vector<double> stepsOf(double length) {
  std::vector<double> out{0};
  while (out.back() + kGrid < length - 0.1) out.push_back(out.back() + kGrid);
  out.push_back(length);
  return out;
}

// The 0.5 m grid on each wall, in pieces from one crossing to the next, so that each crossing is an end to measure to. A
// piece is laid only where there are points all along it; the foot, the top and the corners have lines of their own.
template <class Ground>
void gridOn(const std::vector<Wall>& walls, const MapCloud& cloud, const Ground& ground, std::vector<Segment>& out) {
  constexpr double kBin = kGrid / 2;
  struct On {
    P from, along;
    double length, low, high;  // ground at its ends
    std::set<Key> filled;      // quarter meters along and up that hold a point
  };
  std::vector<On> on;
  std::map<Key, std::vector<std::size_t>> near;  // which walls pass through each square meter or beside it
  for (const auto& w : walls) {
    const double length = (w.b - w.a).norm();
    on.push_back({w.a, (w.b - w.a) / length, length, ground(w.a.x(), w.a.y()), ground(w.b.x(), w.b.y()), {}});
    std::set<Key> squares;
    for (double s = 0; s < length + 0.5; s += 0.5) {
      const P at = w.a + std::min(s, length) * on.back().along;
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy) squares.insert(keyOf(at.x() + dx * kOfWall, at.y() + dy * kOfWall, 1));
    }
    for (const Key& k : squares) near[k].push_back(on.size() - 1);
  }
  for (const auto& p : cloud) {
    const auto found = near.find(keyOf(p.x, p.y, 1));
    if (found == near.end() || !std::isfinite(p.z)) continue;
    for (const std::size_t i : found->second) {
      On& w = on[i];
      const P from = P(p.x, p.y) - w.from;
      const double s = from.dot(w.along);
      if (s < 0 || s > w.length || std::abs(w.along.x() * from.y() - w.along.y() * from.x()) > kOfWall) continue;
      const double up = p.z - (w.low + (w.high - w.low) * s / w.length);
      if (up >= 0) w.filled.insert({int(s / kBin), int(up / kBin)});
    }
  }
  for (std::size_t i = 0; i < on.size(); ++i) {
    const On& w = on[i];
    const double rise = walls[i].rise;
    if (rise < kShortest) continue;
    const auto at = [&](double s, double up) {
      const P flat = w.from + s * w.along;
      return Eigen::Vector3d(flat.x(), flat.y(), w.low + (w.high - w.low) * s / w.length + up);
    };
    // Points all along from one crossing to the next, on either side of the piece.
    const auto held = [&](double from, double to, double across, bool upright) {
      const int cross = int(across / kBin);
      for (double v = from; v < to - 0.05; v += kBin) {
        const int k = int(std::min(v + kBin / 2, to - 0.01) / kBin);
        const auto has = [&](int c) { return w.filled.count(upright ? Key{c, k} : Key{k, c}) > 0; };
        if (!has(cross) && !has(cross - 1)) return false;
      }
      return true;
    };
    const auto along = stepsOf(w.length), up = stepsOf(rise);
    for (std::size_t r = 1; r + 1 < up.size(); ++r)
      for (std::size_t c = 0; c + 1 < along.size(); ++c)
        if (held(along[c], along[c + 1], up[r], false))
          out.push_back({at(along[c], up[r]), at(along[c + 1], up[r]), SegmentKind::Grid});
    for (std::size_t c = 1; c + 1 < along.size(); ++c)
      for (std::size_t r = 0; r + 1 < up.size(); ++r)
        if (held(up[r], up[r + 1], along[c], true))
          out.push_back({at(along[c], up[r]), at(along[c], up[r + 1]), SegmentKind::Grid});
  }
}

}  // namespace

std::vector<Segment> linesOf(const MapCloud& cloud) {
  std::map<Key, float> lowest;
  for (const auto& p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    auto [at, fresh] = lowest.try_emplace(keyOf(p.x, p.y, kGround), p.z);
    if (!fresh) at->second = std::min(at->second, p.z);
  }
  const auto ground = [&](double x, double y) {
    const Key k = keyOf(x, y, kGround);
    float out = std::numeric_limits<float>::infinity();
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        if (const auto at = lowest.find({k.first + dx, k.second + dy}); at != lowest.end()) out = std::min(out, at->second);
    return out;
  };

  std::map<Key, Column> columns;  // in order, so that the result does not depend on the computer
  for (const auto& p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    const float above = p.z - ground(p.x, p.y);
    if (above < kLowest || above > kRoof) continue;
    Column& c = columns[keyOf(p.x, p.y, kCell)];
    c.top = std::max(c.top, p.z);
    if (above <= kHighest) c.sum += P(p.x, p.y), c.points += 1;
  }
  std::vector<Cell> cells;
  std::map<std::pair<double, double>, double> riseAt;
  for (const auto& [key, c] : columns) {
    if (c.points == 0) continue;
    const P at = c.sum / c.points;
    cells.push_back({at, c.points});
    riseAt[{at.x(), at.y()}] = c.top - ground(at.x(), at.y());
  }
  const auto riseOfCell = [&](const Cell& c) { return riseAt.at({c.at.x(), c.at.y()}); };

  std::vector<Segment> out;
  const auto place = [&](const P& at, double rise) { return Eigen::Vector3d(at.x(), at.y(), ground(at.x(), at.y()) + rise); };

  // Round things first; what is left is looked at for walls, a tile at a time.
  std::map<Key, std::vector<Cell>> tiles;
  for (const auto& group : shapes::groupsOf(cells)) {
    if (const auto circle = shapes::circleOf(group)) {
      double rise = 0;
      for (const auto& c : group) rise = std::max(rise, riseOfCell(c));
      if (rise >= kShortest) out.push_back({place(circle->center, 0), place(circle->center, rise), SegmentKind::Pole});
      continue;
    }
    for (const auto& c : group) {
      const Key from = keyOf(c.at.x() - kMargin, c.at.y() - kMargin, kTile),
                to = keyOf(c.at.x() + kMargin, c.at.y() + kMargin, kTile);
      for (int x = from.first; x <= to.first; ++x)
        for (int y = from.second; y <= to.second; ++y) tiles[{x, y}].push_back(c);
    }
  }

  std::vector<Wall> walls;
  for (auto& [key, left] : tiles) {
    const std::vector<Cell> all = left;
    while (true) {
      const auto found = shapes::wallsIn(left);
      if (found.empty()) break;
      std::vector<double> rises;
      for (const auto& c : left) rises.push_back(riseOfCell(c));
      for (const auto& line : found) runsOf(line, left, rises, all, walls);
      left.erase(std::remove_if(left.begin(), left.end(),
                                [&](const Cell& c) {
                                  return std::any_of(found.begin(), found.end(),
                                                     [&](const shapes::Line& l) { return l.off(c.at) <= kOfWall; });
                                }),
                 left.end());
    }
  }
  join(walls);

  // Where two walls meet, both end at the same place, and an edge stands there.
  for (std::size_t i = 0; i < walls.size(); ++i)
    for (std::size_t j = i + 1; j < walls.size(); ++j) {
      Wall &u = walls[i], &v = walls[j];
      const P du = (u.b - u.a).normalized(), dv = (v.b - v.a).normalized();
      if (std::abs(du.x() * dv.y() - du.y() * dv.x()) < 0.5) continue;  // 30 degrees
      const P at = shapes::crossing({u.a, du}, {v.a, dv});
      P* ends[2] = {nullptr, nullptr};
      for (P* e : {&u.a, &u.b})
        if ((*e - at).norm() <= 0.3) ends[0] = e;
      for (P* e : {&v.a, &v.b})
        if ((*e - at).norm() <= 0.3) ends[1] = e;
      if (!ends[0] || !ends[1]) continue;
      *ends[0] = *ends[1] = at;
      const double rise = std::min(u.rise, v.rise);
      if (rise >= kShortest) out.push_back({place(at, 0), place(at, rise), SegmentKind::Corner});
    }
  for (const auto& w : walls) {
    out.push_back({place(w.a, 0), place(w.b, 0), SegmentKind::Ground});
    if (w.rise >= kShortest) out.push_back({place(w.a, w.rise), place(w.b, w.rise), SegmentKind::Top});
  }
  gridOn(walls, cloud, ground, out);
  return out;
}

void writeLines(const std::vector<Segment>& lines, const Eigen::Vector3d& origin, int epsg, const std::string& path,
                Units units) {
  const LengthUnit unit = unitOf(units, epsg);
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat ascii 1.0\ncomment 3D edges and lines, in " << unit.name << "\n";
  if (epsg != 0) out << "comment EPSG " << epsg << "\n";
  out << "comment kind: 0 wall foot, 1 wall top as scanned, 2 corner, 3 pole, 4 grid "
      << (unit.meters == 1 ? "0.5 m" : "1.64 US ft") << " apart on a scanned wall (not an edge)\n"
      << "element vertex " << 2 * lines.size() << "\nproperty double x\nproperty double y\nproperty double z\n"
      << "element edge " << lines.size() << "\nproperty int vertex1\nproperty int vertex2\nproperty uchar kind\nend_header\n";
  for (const auto& s : lines)
    for (const Eigen::Vector3d& end : {s.a, s.b}) {
      const Eigen::Vector3d p = (end + origin) / unit.meters;
      char text[120];
      std::snprintf(text, sizeof text, "%.4f %.4f %.4f\n", p.x(), p.y(), p.z());
      out << text;
    }
  for (std::size_t i = 0; i < lines.size(); ++i) out << 2 * i << ' ' << 2 * i + 1 << ' ' << int(lines[i].kind) << '\n';
  out.flush();
  if (!out) throw std::runtime_error("cannot write " + path);
}

void writePoints(const MapCloud& cloud, std::size_t count, const Eigen::Vector3d& origin, int epsg, const std::string& path,
                 Units units) {
  const LengthUnit unit = unitOf(units, epsg);
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat ascii 1.0\ncomment edge points, in " << unit.name << "\n";
  if (epsg != 0) out << "comment EPSG " << epsg << "\n";
  out << "element vertex " << count << "\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
  for (std::size_t i = 0; i < count; ++i) {
    const auto& p = cloud[i];
    char text[120];
    std::snprintf(text, sizeof text, "%.4f %.4f %.4f\n", (p.x + origin.x()) / unit.meters, (p.y + origin.y()) / unit.meters,
                  (p.z + origin.z()) / unit.meters);
    out << text;
  }
  out.flush();
  if (!out) throw std::runtime_error("cannot write " + path);
}

}  // namespace lio_sam_offline
