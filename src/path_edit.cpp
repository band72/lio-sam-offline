#include "lio_sam_offline/path_edit.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

using Eigen::Vector3d;

void check(const Map& map, const Stretch& s) {
  if (map.sizes.empty() || map.sizes.size() != map.trajectory.size())
    throw std::runtime_error("this map does not record which scan each point came from; process the bag again to edit its path");
  if (s.last() >= map.trajectory.size()) throw std::runtime_error("the stretch is not on the path");
}

// 1 on the stretch, falling smoothly to 0 at `fade` metres of travel from it.
std::vector<double> weights(const std::vector<TrajectoryPoint>& path, const Stretch& s, double fade) {
  std::vector<double> out(path.size(), 0);
  const auto at = [&](double away) {
    if (away >= fade) return 0.0;
    const double x = 1 - away / fade;
    return x * x * (3 - 2 * x);
  };
  for (std::size_t k = s.first(); k <= s.last(); ++k) out[k] = 1;
  double away = 0;
  for (std::size_t k = s.first(); k-- > 0;) out[k] = at(away += (path[k + 1].position - path[k].position).norm());
  away = 0;
  for (std::size_t k = s.last() + 1; k < path.size(); ++k) out[k] = at(away += (path[k].position - path[k - 1].position).norm());
  return out;
}

}  // namespace

Vector3d middleOf(const Map& map, const Stretch& s) {
  Vector3d sum = Vector3d::Zero();
  for (std::size_t k = s.first(); k <= s.last(); ++k) sum += map.trajectory.at(k).position;
  return sum / double(s.last() - s.first() + 1);
}

std::vector<TrajectoryPoint> movedPath(const Map& map, const Stretch& s, const PathChange& change, double fade) {
  check(map, s);
  const Vector3d middle = middleOf(map, s);
  const auto weight = weights(map.trajectory, s, fade);
  auto path = map.trajectory;
  const double angle = change.turn.norm();
  const Vector3d axis = angle > 0 ? Vector3d(change.turn / angle) : Vector3d::UnitZ();
  for (std::size_t k = 0; k < path.size(); ++k) {
    if (weight[k] == 0) continue;
    const Eigen::Matrix3d turn = Eigen::AngleAxisd(weight[k] * angle, axis).toRotationMatrix();
    path[k].position = middle + turn * (path[k].position - middle) + weight[k] * change.shift;
    if (angle > 0) path[k].rollPitchYaw = rollPitchYawOf(turn * map.trajectory[k].transform().linear());
  }
  return path;
}

void movePoints(Map& map, const std::vector<Eigen::Isometry3d>& moves) {
  map.cloud.reset(new MapCloud(*map.cloud));
  std::size_t i = 0;
  for (const auto count : {&KeyframeSize::corners, &KeyframeSize::surfaces})
    for (std::size_t k = 0; k < map.sizes.size(); ++k)
      for (std::uint32_t n = 0; n < map.sizes[k].*count; ++n, ++i) {
        auto& p = (*map.cloud)[i];
        p.getVector3fMap() = (moves[k] * p.getVector3fMap().cast<double>()).cast<float>();
      }
}

std::vector<float> heightsAbovePath(const Map& map) {
  std::vector<float> out;
  if (map.sizes.empty() || map.sizes.size() != map.trajectory.size()) return out;
  out.reserve(map.cloud->size());
  for (const auto part : {&KeyframeSize::corners, &KeyframeSize::surfaces})
    for (std::size_t k = 0; k < map.sizes.size(); ++k)
      for (std::uint32_t n = 0; n < map.sizes[k].*part; ++n)
        out.push_back((*map.cloud)[out.size()].z - float(map.trajectory[k].position.z()));
  return out;
}

Map moveStretch(const Map& map, const Stretch& stretch, const PathChange& change, double fade) {
  Map out = map;
  out.trajectory = movedPath(map, stretch, change, fade);
  out.unadjusted.clear();  // Adjust starts from the edited path
  out.accuracy.clear();
  std::vector<Eigen::Isometry3d> moves;
  for (std::size_t k = 0; k < out.trajectory.size(); ++k)
    moves.push_back(out.trajectory[k].transform() * map.trajectory[k].transform().inverse());
  movePoints(out, moves);
  return out;
}

Map deleteStretch(const Map& map, const Stretch& s) {
  check(map, s);
  const std::size_t first = s.first(), count = s.last() - first + 1;
  if (map.trajectory.size() < count + 2) throw std::runtime_error("deleting this stretch would leave no path");
  const auto gone = [&](std::size_t k) { return k >= first && k < first + count; };

  Map out = map;
  out.cloud.reset(new MapCloud);
  out.cloud->reserve(map.cloud->size());
  auto from = map.cloud->begin();
  for (const auto part : {&KeyframeSize::corners, &KeyframeSize::surfaces})
    for (std::size_t k = 0; k < map.sizes.size(); ++k) {
      const auto to = from + map.sizes[k].*part;
      if (!gone(k)) out.cloud->insert(out.cloud->end(), from, to);
      from = to;
    }
  if (out.cloud->empty()) throw std::runtime_error("deleting this stretch would leave no map points");
  const auto cut = [&](auto& list) { list.erase(list.begin() + long(first), list.begin() + long(first + count)); };
  cut(out.trajectory);
  cut(out.sizes);
  if (!out.unadjusted.empty()) cut(out.unadjusted);
  if (!out.accuracy.empty()) cut(out.accuracy);
  // The scans on both sides of the stretch go too: they ran from or to a keyframe that is gone.
  out.scans.erase(std::remove_if(out.scans.begin(), out.scans.end(),
                                 [&](const ScanPose& x) { return gone(x.after) || x.after + 1 == first; }),
                  out.scans.end());
  for (auto& x : out.scans)
    if (x.after >= first) x.after -= std::uint32_t(count);
  for (auto& l : out.landmarks) {
    l.seen.erase(std::remove_if(l.seen.begin(), l.seen.end(), [&](const Sighting& x) { return gone(x.keyframe); }), l.seen.end());
    for (auto& x : l.seen)
      if (x.keyframe > first) x.keyframe -= count;
  }
  return out;
}

}  // namespace lio_sam_offline
