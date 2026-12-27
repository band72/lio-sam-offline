#include "point_errors.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

#include "../../src/text_file.hpp"
#include "lio_sam_offline/units.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

// Which way the path goes at a keyframe, from positions at least a metre apart: a single step may be too short to tell.
Vector2d directionAt(const std::vector<TrajectoryPoint>& path, std::size_t k) {
  Vector2d ahead = Vector2d::Zero();
  for (std::size_t reach = 1; reach < path.size() && ahead.norm() < 1; ++reach)
    ahead = (path[std::min(k + reach, path.size() - 1)].position - path[k >= reach ? k - reach : 0].position).head<2>();
  return ahead.norm() > 0 ? Vector2d(ahead.normalized()) : ahead;
}

double sizeOf(const PointError& e, bool height) {
  const Vector3d v = e.before.value_or(e.error);
  return height ? std::abs(v.z()) : v.head<2>().norm();
}

}  // namespace

std::vector<PointError> pointErrors(const Map& map) {
  std::vector<PointError> out;
  if (!map.origin) return out;
  const auto& path = map.trajectory;
  std::vector<double> travelled(path.size(), 0);
  for (std::size_t k = 1; k < path.size(); ++k)
    travelled[k] = travelled[k - 1] + (path[k].position - path[k - 1].position).norm();
  for (const auto& l : map.landmarks) {
    if (!l.surveyed) continue;
    const bool shaped = influenceOf(map, l) != Influence::None;
    const auto errorOn = [&](const std::vector<TrajectoryPoint>& where, const Sighting& s) {
      Vector3d e = where.at(s.keyframe).transform() * s.local + *map.origin - *l.surveyed;
      if (!l.hasHeight) e.z() = 0;
      return e;
    };
    auto seen = l.seen;
    std::stable_sort(seen.begin(), seen.end(), [](const Sighting& a, const Sighting& b) { return a.keyframe < b.keyframe; });
    for (std::size_t i = 0; i < seen.size(); ++i) {
      const auto& s = seen[i];
      PointError e{l.name,
                   l.check,
                   l.hasHeight,
                   l.horizontal,
                   l.vertical,
                   useOf(l),
                   shaped,
                   i + 1,
                   seen.size(),
                   s.keyframe,
                   path.at(s.keyframe).time,
                   path[s.keyframe].time - path[0].time,
                   travelled[s.keyframe],
                   s.local.norm(),
                   errorOn(path, s),
                   0,
                   0,
                   {}};
      const Vector2d to = directionAt(path, s.keyframe);
      e.ahead = e.error.head<2>().dot(to);
      e.left = to.x() * e.error.y() - to.y() * e.error.x();
      if (map.unadjusted.size() == path.size()) e.before = errorOn(map.unadjusted, s);
      out.push_back(std::move(e));
    }
  }
  std::stable_sort(out.begin(), out.end(), [](const PointError& a, const PointError& b) { return a.keyframe < b.keyframe; });
  return out;
}

void writePointErrors(const Map& map, const std::string& path) {
  const double unit = unitOf(map.units, map.epsg).metres;
  std::string text =
      "name,use,shaped_path,pass,keyframe,time,distance,range,dx,dy,dz,horizontal,ahead,left,before_dx,before_dy,before_dz\n";
  const auto offsets = [&](const Vector3d& e, bool height) {
    return format("%.4f,%.4f,", e.x() / unit, e.y() / unit) + (height ? format("%.4f", e.z() / unit) : "");
  };
  for (const auto& e : pointErrors(map)) {
    checkLandmarkName(e.name);
    text += e.name + "," + e.use + "," + (e.shaped ? "yes," : "no,") + std::to_string(e.pass) + "," + std::to_string(e.keyframe) +
            format(",%.6f,%.3f,%.3f,", e.time, e.distance / unit, e.range / unit) + offsets(e.error, e.hasHeight) +
            format(",%.4f,%.4f,%.4f,", e.error.head<2>().norm() / unit, e.ahead / unit, e.left / unit) +
            (e.before ? offsets(*e.before, e.hasHeight) : ",,") + "\n";
  }
  writeFile(path, text);
}

std::optional<Growth> growingError(const std::vector<PointError>& errors) {
  constexpr double kChance = 0.04;    // of seeing such a run anywhere in errors that are only random
  constexpr double kSmallest = 0.02;  // metres of growth; less is how exactly points are picked
  std::optional<Growth> best;
  for (const bool height : {false, true}) {
    std::vector<std::size_t> at;
    for (std::size_t i = 0; i < errors.size(); ++i)
      if (height ? errors[i].countsHeight() : errors[i].horizontal) at.push_back(i);
    // Of `run` random numbers in a row, one order in run! is a growing one, and there are so many places for it.
    std::size_t fewest = 2;
    for (double orders = 2; fewest <= at.size() && double(at.size() - fewest + 1) / orders > kChance;
         orders *= double(++fewest)) {
    }
    const auto size = [&](std::size_t i) { return sizeOf(errors[at[i]], height); };
    for (std::size_t first = 0, last; first < at.size(); first = last + 1) {
      for (last = first;
           last + 1 < at.size() && size(last + 1) > size(last) && errors[at[last + 1]].distance > errors[at[last]].distance;)
        ++last;
      const double grown = size(last) - size(first);
      if (last - first + 1 < fewest || grown < kSmallest || grown < size(last) / 2) continue;
      if (!best || grown > best->to - best->from) best = Growth{at[first], at[last], size(first), size(last), height};
    }
  }
  return best;
}

}  // namespace lio_sam_offline
