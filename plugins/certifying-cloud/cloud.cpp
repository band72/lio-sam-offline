#include "cloud.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>

#include "lio_sam_offline/las_read.hpp"
#include "snap_landmark.hpp"

namespace lio_sam_offline {
namespace {

using V = Eigen::Vector3d;

constexpr double kAround = 6.5;         // metres kept around a surveyed point: as far as a corner is looked for
constexpr double kBeside = 0.5;         // how far from its surveyed place a corner or pole may be
constexpr std::size_t kMost = 300'000;  // points kept for one surveyed point; beyond, every second one is dropped

// What the files hold around one surveyed point. Places are from its x and y; z is the height itself.
struct Near {
  std::vector<Eigen::Vector3f> at;
  std::vector<std::uint8_t> classes;
  std::size_t every = 1, seen = 0;
  void add(const V& p, std::uint8_t cls) {
    if (seen++ % every != 0) return;
    at.push_back(p.cast<float>()), classes.push_back(cls);
    if (at.size() < kMost) return;
    for (std::size_t i = 0; 2 * i < at.size(); ++i) at[i] = at[2 * i], classes[i] = classes[2 * i];
    at.resize((at.size() + 1) / 2), classes.resize(at.size());
    every *= 2;
  }
};

// A plane z = a x + b y + c through these points, given as (a, b, c), leaving out what lies off it. Nothing unless at least 5
// remain and lie on three sides of the middle.
std::optional<Eigen::Vector3d> planeAt(std::vector<Eigen::Vector3f> points) {
  Eigen::Vector3d plane;
  for (int round = 0; round < 8; ++round) {
    if (points.size() < 5) return std::nullopt;
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
      const Eigen::Vector3d row(p.x(), p.y(), 1);
      a += row * row.transpose(), b += row * double(p.z());
    }
    plane = a.ldlt().solve(b);
    const auto off = [&](const Eigen::Vector3f& p) { return p.z() - (plane.x() * p.x() + plane.y() * p.y() + plane.z()); };
    double squares = 0;
    for (const auto& p : points) squares += off(p) * off(p);
    const double limit = std::max(0.05, 2.0 * std::sqrt(squares / double(points.size())));
    const std::size_t before = points.size();
    points.erase(std::remove_if(points.begin(), points.end(), [&](const auto& p) { return std::abs(off(p)) > limit; }),
                 points.end());
    if (points.size() == before) break;
  }
  if (points.size() < 5 || !plane.allFinite()) return std::nullopt;
  bool side[4] = {};
  for (const auto& p : points) side[(p.x() > 0) + 2 * (p.y() > 0)] = true;
  if (std::count(side, side + 4, true) < 3) return std::nullopt;
  return plane;
}

std::pair<int, int> cellOf(const Eigen::Vector3f& p) {  // 0.25 m
  return {int(std::floor(p.x() / 0.25f)), int(std::floor(p.y() / 0.25f))};
}

// The height of the ground at (0, 0): from the points the file calls ground there, else from the lowest surface.
std::optional<double> groundAt(const Near& near) {
  for (const double reach : {1.0, 2.0}) {
    std::vector<Eigen::Vector3f> sorted, eligible;          // class 2; what may be ground
    std::map<std::pair<int, int>, Eigen::Vector3f> lowest;  // in cells of 0.25 m
    for (std::size_t i = 0; i < near.at.size(); ++i) {
      const auto& p = near.at[i];
      if (p.head<2>().norm() > reach) continue;
      const std::uint8_t cls = near.classes[i];
      if (cls == 2) sorted.push_back(p);
      if ((cls >= 3 && cls <= 6) || cls == 9 || cls == 17) continue;  // vegetation, building, water, bridge
      eligible.push_back(p);
      const std::pair cell = cellOf(p);
      const auto [it, first] = lowest.try_emplace(cell, p);
      if (!first && p.z() < it->second.z()) it->second = p;
    }
    if (const auto plane = planeAt(std::move(sorted))) return plane->z();
    std::vector<float> heights;
    for (const auto& [cell, p] : lowest) heights.push_back(p.z());
    if (heights.size() < 5) continue;
    std::nth_element(heights.begin(), heights.begin() + std::ptrdiff_t(heights.size() / 4), heights.end());
    // Far above the lower quarter is not ground: a roof or a car. The rest allows for a slope.
    const double highest = heights[heights.size() / 4] + 0.2 + 0.3 * reach;
    std::vector<Eigen::Vector3f> low;
    for (const auto& [cell, p] : lowest)
      if (p.z() <= highest) low.push_back(p);
    auto plane = planeAt(std::move(low));
    // The lowest points lie below the ground by the scanner's noise: fit again through all that is near that level.
    for (int round = 0; round < 2 && plane; ++round) {
      const auto above = [&](const Eigen::Vector3f& p) { return p.z() - (plane->x() * p.x() + plane->y() * p.y() + plane->z()); };
      // Where something rises from the ground, as a wall does, its foot is not ground. A roof or treetop leaves a gap.
      std::set<std::pair<int, int>> rising;
      for (const auto& p : eligible)
        if (const double up = above(p); up > 0.1 && up < 0.5) rising.insert(cellOf(p));
      std::vector<Eigen::Vector3f> level;
      for (const auto& p : eligible)
        if (std::abs(above(p)) <= 0.1 && !rising.count(cellOf(p))) level.push_back(p);
      plane = planeAt(std::move(level));
    }
    if (plane) return plane->z();
  }
  return std::nullopt;
}

// The building corner or pole within reach of (0, 0).
std::optional<Eigen::Vector2d> cornerAt(const Near& near) {
  if (near.at.empty()) return std::nullopt;
  Map map;
  map.las = std::make_shared<LasInfo>();
  map.cloud.reset(new MapCloud);
  map.cloud->reserve(near.at.size());
  const float base = near.at.front().z();
  for (const auto& p : near.at) {
    pcl::PointXYZI out;
    out.x = p.x(), out.y = p.y(), out.z = p.z() - base;
    map.cloud->push_back(out);
  }
  const auto found = snapLandmark(map, Eigen::Vector2d::Zero(), kBeside, [](std::size_t) { return true; });
  if (!found) return std::nullopt;
  return found->at.head<2>();
}

}  // namespace

CloudMeasure measureCloud(const std::vector<std::string>& files, const std::vector<Landmark>& surveyed) {
  CloudMeasure out;
  // Which surveyed points are within reach of a place: those of its square and of the eight around it.
  const auto square = [](double v) { return std::int64_t(std::floor(v / kAround)); };
  std::map<std::pair<std::int64_t, std::int64_t>, std::vector<std::size_t>> squares;
  for (std::size_t i = 0; i < surveyed.size(); ++i)
    if (surveyed[i].surveyed) squares[{square(surveyed[i].surveyed->x()), square(surveyed[i].surveyed->y())}].push_back(i);

  std::vector<Near> near(surveyed.size());
  for (const auto& file : files) {
    const LasFrame frame = lasFrame(file);
    const std::string name = std::filesystem::path(file).filename().string();
    if (!frame.note.empty()) out.notes.push_back(name + ": " + frame.note);
    if (!out.map.origin)
      out.map.units = std::abs(frame.horizontal - kUsSurveyFoot) < 1e-10 ? Units::UsSurveyFeet : Units::Metres,
      out.map.origin = V::Zero();
    forEachLasPoint(file, [&](const V& p, std::uint8_t cls) {
      const auto x = square(p.x()), y = square(p.y());
      for (auto dx = -1; dx <= 1; ++dx)
        for (auto dy = -1; dy <= 1; ++dy) {
          const auto found = squares.find({x + dx, y + dy});
          if (found == squares.end()) continue;
          for (const std::size_t i : found->second) {
            const V from(p.x() - surveyed[i].surveyed->x(), p.y() - surveyed[i].surveyed->y(), p.z());
            if (from.head<2>().squaredNorm() <= kAround * kAround) near[i].add(from, cls);
          }
        }
    });
  }

  V origin = V::Zero();
  for (const auto& l : surveyed)
    if (l.surveyed) {
      origin = V(std::floor(l.surveyed->x()), std::floor(l.surveyed->y()), 0);
      break;
    }
  out.map.origin = origin;
  out.map.las = std::make_shared<LasInfo>();
  out.map.cloud.reset(new MapCloud);
  out.map.trajectory = {{0, V::Zero(), V::Zero()}};  // where the sightings are counted from

  for (std::size_t i = 0; i < surveyed.size(); ++i) {
    Landmark l = surveyed[i];
    l.seen.clear();
    l.used = !l.check;
    if (l.surveyed) {
      const auto height = groundAt(near[i]);
      const auto flat = cornerAt(near[i]);
      l.horizontal = flat.has_value();
      l.vertical = l.hasHeight && height.has_value();
      if (l.horizontal || l.vertical) {
        V at = *l.surveyed;
        if (flat) at.head<2>() += *flat;
        if (l.vertical) at.z() = *height;
        l.seen = {{0, at - origin}};
      }
    }
    out.map.landmarks.push_back(std::move(l));
  }
  return out;
}

}  // namespace lio_sam_offline
