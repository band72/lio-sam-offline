#include "profile.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "lio_sam_offline/path_edit.hpp"

namespace lio_sam_offline {
namespace {

std::vector<double> distances(const std::vector<TrajectoryPoint>& path) {
  std::vector<double> at(path.size(), 0);
  for (std::size_t k = 1; k < path.size(); ++k) at[k] = at[k - 1] + (path[k].position - path[k - 1].position).norm();
  return at;
}

}  // namespace

std::vector<ControlHeight> controlHeights(const Map& map) {
  std::vector<ControlHeight> out;
  if (!map.origin) return out;
  for (const auto& l : map.landmarks) {
    if (!l.surveyed || !l.hasHeight) continue;
    for (const auto& s : l.seen) {
      const double off = l.surveyed->z() - map.origin->z() - positionOf(map, s).z();
      out.push_back({l.name, s.keyframe, map.trajectory.at(s.keyframe).position.z() + off, correctsHeight(l)});
    }
  }
  return out;
}

std::vector<std::size_t> usualGrips(const std::vector<TrajectoryPoint>& path, const std::vector<std::size_t>& control) {
  if (path.empty()) return {};
  constexpr double kSpaces = 10;
  const auto at = distances(path);
  std::vector<std::size_t> fixed{0, path.size() - 1};
  for (const std::size_t k : control)
    if (k < path.size()) fixed.push_back(k);
  std::sort(fixed.begin(), fixed.end());
  fixed.erase(std::unique(fixed.begin(), fixed.end()), fixed.end());
  std::vector<std::size_t> out{0};
  for (std::size_t i = 1; i < fixed.size(); ++i) {
    const double from = at[fixed[i - 1]], length = at[fixed[i]] - from;
    const int spaces = at.back() > 0 ? int(std::ceil(length / at.back() * kSpaces - 1e-6)) : 1;
    for (int n = 1; n < spaces; ++n) {
      const auto k = std::size_t(std::lower_bound(at.begin(), at.end(), from + length * n / spaces) - at.begin());
      if (k > out.back() && k < fixed[i]) out.push_back(k);
    }
    out.push_back(fixed[i]);
  }
  return out;
}

std::vector<double> riseOf(const std::vector<TrajectoryPoint>& path, const std::vector<std::size_t>& grips, std::size_t grip,
                           double metres) {
  const auto here = std::find(grips.begin(), grips.end(), grip);
  if (here == grips.end() || grip >= path.size()) throw std::runtime_error("there is no grip at this position");
  const auto at = distances(path);
  std::vector<double> rise(path.size(), 0);
  const auto share = [&](std::size_t k, std::size_t end) {  // 1 at the grip, 0 at the grip `end`
    const double whole = std::abs(at[end] - at[grip]);
    const double x = whole > 0 ? 1 - std::abs(at[k] - at[grip]) / whole : k == grip ? 1 : 0;
    return x * x * (3 - 2 * x);
  };
  const std::size_t first = here == grips.begin() ? 0 : *(here - 1);
  const std::size_t last = here + 1 == grips.end() ? path.size() - 1 : *(here + 1);
  for (std::size_t k = first; k <= last && k < path.size(); ++k) {
    const bool open = k <= grip ? here == grips.begin() : here + 1 == grips.end();
    rise[k] = metres * (open || k == grip ? 1 : share(k, k < grip ? first : last));
  }
  return rise;
}

Map raiseHeights(const Map& map, const std::vector<double>& rise, const std::string& setTo) {
  if (rise.size() != map.trajectory.size()) throw std::runtime_error("the heights are not those of this path");
  auto path = map.trajectory;
  for (std::size_t k = 0; k < path.size(); ++k) path[k].position.z() += rise[k];
  Map out = withPath(map, std::move(path));
  const auto l = std::find_if(map.landmarks.begin(), map.landmarks.end(), [&](const Landmark& x) { return x.name == setTo; });
  auto& known = out.history.landmarks;
  if (!setTo.empty() && l != map.landmarks.end()) {
    known.erase(std::remove_if(known.begin(), known.end(), [&](const ShapingPoint& p) { return p.name == setTo; }), known.end());
    known.push_back({l->name, l->surveyed, l->hasHeight});
  }
  return out;
}

std::optional<LoopApart> loopApart(const Map& map, const std::vector<double>& rise) {
  constexpr double kNoticeable = 0.005;
  std::optional<LoopApart> worst;
  for (const auto& l : map.loops) {
    const double apart = std::abs(rise.at(l.now) - rise.at(l.before));
    if (apart > (worst ? worst->metres : kNoticeable)) worst = LoopApart{l, apart};
  }
  return worst;
}

}  // namespace lio_sam_offline
