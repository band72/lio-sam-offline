#include "lio_sam_offline/path_edit.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

using Eigen::Vector3d;

void check(const Map& map, const Stretch& s) {
  if (map.sizes.empty() || map.sizes.size() != map.trajectory.size())
    throw std::runtime_error("this map does not record which scan each point came from; process the bag again to edit its path");
  if (s.last() >= map.trajectory.size()) throw std::runtime_error("the stretch is not on the path");
}

std::int64_t timeOf(const TrajectoryPoint& p) { return p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9); }
bool sameTime(std::int64_t a, std::int64_t b) { return std::abs(a - b) < 1000; }  // older maps kept only a rounded time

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

namespace {
void rememberEdit(Map& out, const Map& before, const std::function<bool(std::size_t)>& changed) {
  out.history.edited = true;
  auto& at = out.history.editedAt;
  for (const auto& l : before.landmarks) {
    if (!l.surveyed || std::none_of(l.seen.begin(), l.seen.end(), [&](const Sighting& s) { return changed(s.keyframe); }))
      continue;
    at.erase(std::remove_if(at.begin(), at.end(), [&](const ShapingPoint& p) { return p.name == l.name; }), at.end());
    at.push_back({l.name, l.surveyed, l.hasHeight});
  }
}
}  // namespace

void noteBent(Map& map, const std::vector<TrajectoryPoint>& before) {
  // Above the rounding of saved positions, kilometres from the start.
  constexpr double kMetres = 1e-3, kRadians = 1e-4;
  const auto& path = map.trajectory;
  if (!map.rebuilt || path.empty()) return;
  // The one move that turns `before` into the path, if there is one: what is left over at any keyframe is a bend.
  Eigen::Vector4d sum = Eigen::Vector4d::Zero();
  Eigen::Vector3d from = Eigen::Vector3d::Zero(), to = Eigen::Vector3d::Zero();
  for (std::size_t k = 0; k < path.size(); ++k) {
    const Eigen::Quaterniond turn(Eigen::Matrix3d(path[k].transform().linear() * before[k].transform().linear().transpose()));
    sum += turn.coeffs().dot(sum) < 0 ? Eigen::Vector4d(-turn.coeffs()) : turn.coeffs();
    from += before[k].position / double(path.size());
    to += path[k].position / double(path.size());
  }
  const Eigen::Matrix3d turn = Eigen::Quaterniond(sum.normalized()).toRotationMatrix();
  for (std::size_t k = 0; k < path.size(); ++k) {
    const Eigen::Matrix3d off = (turn * before[k].transform().linear()).transpose() * path[k].transform().linear();
    if ((path[k].position - to - turn * (before[k].position - from)).norm() > kMetres ||
        Eigen::AngleAxisd(off).angle() > kRadians) {
      map.rebuilt->pathChanged = true;
      return;
    }
  }
}

Map withPath(const Map& map, std::vector<TrajectoryPoint> path) {
  check(map, {0, 0});
  Map out = map;
  out.trajectory = std::move(path);
  out.unadjusted.clear();  // Adjust starts from the edited path
  out.accuracy.clear();
  out.history.movedWhole = false;
  std::vector<Eigen::Isometry3d> moves;
  for (std::size_t k = 0; k < out.trajectory.size(); ++k)
    moves.push_back(out.trajectory[k].transform() * map.trajectory[k].transform().inverse());
  movePoints(out, moves);
  noteBent(out, map.trajectory);
  rememberEdit(out, map, [&](std::size_t k) {
    return (out.trajectory[k].position - map.trajectory[k].position).norm() > 1e-4 ||
           (out.trajectory[k].rollPitchYaw - map.trajectory[k].rollPitchYaw).norm() > 1e-5;
  });
  return out;
}

Map moveStretch(const Map& map, const Stretch& stretch, const PathChange& change, double fade) {
  return withPath(map, movedPath(map, stretch, change, fade));
}

Map smoothStretch(const Map& map, const Stretch& s, double metres) {
  check(map, s);
  if (!(metres > 0)) throw std::runtime_error("smooth over a length above 0");
  const auto& path = map.trajectory;
  std::vector<double> at(path.size(), 0);
  for (std::size_t k = 1; k < path.size(); ++k) at[k] = at[k - 1] + (path[k].position - path[k - 1].position).norm();
  auto out = path;
  for (std::size_t k = s.first(); k <= s.last(); ++k) {
    const double inside = std::min(at[k] - at[s.first()], at[s.last()] - at[k]);
    const double share = inside >= metres ? 1 : std::pow(inside / metres, 2) * (3 - 2 * inside / metres);
    if (share <= 0) continue;
    // The parabola that fits best around it, seen from it: a plain average would cut corners.
    const Eigen::Matrix3d here = path[k].transform().linear();
    Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
    Eigen::Matrix<double, 3, 6> right = Eigen::Matrix<double, 3, 6>::Zero();
    std::size_t used = 0;
    const auto add = [&](std::size_t i) {
      const double x = (at[i] - at[k]) / metres, taper = 1 - std::abs(x * x * x), weight = taper * taper * taper;
      const Eigen::AngleAxisd turn(Eigen::Matrix3d(here.transpose() * path[i].transform().linear()));
      Eigen::Matrix<double, 6, 1> value;
      value << path[i].position - path[k].position, turn.angle() * turn.axis();
      const Vector3d row(1, x, x * x);
      normal += weight * row * row.transpose();
      right += weight * row * value.transpose();
      ++used;
    };
    for (std::size_t i = k; i < path.size() && at[i] - at[k] < metres; ++i) add(i);
    for (std::size_t i = k; i-- > 0 && at[k] - at[i] < metres;) add(i);
    if (used < 5) continue;  // the parabola would go through all of them
    const Eigen::FullPivLU<Eigen::Matrix3d> solver(normal);
    if (!solver.isInvertible()) continue;
    const Eigen::Matrix<double, 6, 1> change = share * solver.solve(right).row(0).transpose();
    out[k].position += change.head<3>();
    const Vector3d turn = change.tail<3>();
    if (const double angle = turn.norm(); angle > 0)
      out[k].rollPitchYaw = rollPitchYawOf(here * Eigen::AngleAxisd(angle, turn / angle).toRotationMatrix());
  }
  return withPath(map, std::move(out));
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
  // The scans on both sides of the stretch go too: they ran from or to a keyframe that is gone. But an inserted node right
  // after it keeps its own, now relative to the keyframe before the stretch: that is what says that it was inserted.
  const std::size_t next = s.last() + 1;
  if (first > 0 && isInsertedNode(map, next))
    for (auto& x : out.scans)
      if (x.after == s.last() && sameTime(x.timeNs, timeOf(map.trajectory[next]))) {
        x.after = std::uint32_t(first - 1);
        x.pose = map.trajectory[first - 1].transform().inverse() * map.trajectory[next].transform();
      }
  // Those of the keyframe before the stretch go, except the one just made.
  out.scans.erase(std::remove_if(out.scans.begin(), out.scans.end(),
                                 [&](const ScanPose& x) {
                                   const bool kept = x.after + 1 == first && isInsertedNode(map, next) &&
                                                     sameTime(x.timeNs, timeOf(map.trajectory[next]));
                                   return gone(x.after) || (x.after + 1 == first && !kept);
                                 }),
                  out.scans.end());
  for (auto& x : out.scans)
    if (x.after >= first) x.after -= std::uint32_t(count);
  out.loops.erase(
      std::remove_if(out.loops.begin(), out.loops.end(), [&](const LoopLink& l) { return gone(l.now) || gone(l.before); }),
      out.loops.end());
  for (auto& l : out.loops)
    for (auto* k : {&l.now, &l.before})
      if (*k > first) *k -= count;
  for (auto& l : out.landmarks) {
    l.seen.erase(std::remove_if(l.seen.begin(), l.seen.end(), [&](const Sighting& x) { return gone(x.keyframe); }), l.seen.end());
    for (auto& x : l.seen)
      if (x.keyframe > first) x.keyframe -= count;
  }
  rememberEdit(out, map, gone);
  return out;
}

std::vector<Eigen::Isometry3d> scanPoses(const Map& map) {
  const auto& path = map.trajectory;
  std::vector<Eigen::Isometry3d> out(map.scans.size(), Eigen::Isometry3d::Identity());
  for (std::size_t from = 0, to = 0; from < map.scans.size(); from = to) {
    const std::size_t k = map.scans[from].after;
    while (to < map.scans.size() && map.scans[to].after == k) ++to;
    if (k >= path.size()) continue;
    const auto& last = map.scans[to - 1];
    const bool meets = k + 1 < path.size() && sameTime(last.timeNs, timeOf(path[k + 1]));
    const Eigen::Isometry3d left =
        meets ? last.pose.inverse() * path[k].transform().inverse() * path[k + 1].transform() : Eigen::Isometry3d::Identity();
    const Eigen::AngleAxisd turn(left.linear());
    const double begin = double(timeOf(path[k])), span = double(last.timeNs) - begin;
    for (std::size_t i = from; i < to; ++i) {
      const double part = span > 0 ? (double(map.scans[i].timeNs) - begin) / span : 0;
      out[i] = path[k].transform() * map.scans[i].pose * Eigen::Translation3d(part * left.translation()) *
               Eigen::AngleAxisd(part * turn.angle(), turn.axis());
    }
    if (meets) out[to - 1] = path[k + 1].transform();
  }
  return out;
}

bool isNode(const Map& map, std::size_t scan) {
  const auto& s = map.scans.at(scan);
  const std::size_t next = std::size_t(s.after) + 1;
  return next < map.trajectory.size() && sameTime(s.timeNs, timeOf(map.trajectory[next]));
}

Map insertNode(const Map& map, std::size_t scan) {
  check(map, {0, 0});
  if (map.scans.empty())
    throw std::runtime_error("this map did not record its scans; process the recording again to insert nodes");
  if (scan >= map.scans.size() || map.scans[scan].after >= map.trajectory.size())
    throw std::runtime_error("there is no such scan");
  if (isNode(map, scan)) throw std::runtime_error("this scan is a node already");
  const std::vector<Eigen::Isometry3d> at = scanPoses(map);
  const std::size_t k = map.scans[scan].after;
  const auto pointAt = [&](const Eigen::Isometry3d& pose) {
    const std::int64_t ns = map.scans[scan].timeNs;
    return TrajectoryPoint{double(ns) * 1e-9, pose.translation(), rollPitchYawOf(pose.linear()), ns};
  };

  Map out = map;
  out.trajectory.insert(out.trajectory.begin() + long(k + 1), pointAt(at[scan]));
  out.sizes.insert(out.sizes.begin() + long(k + 1), KeyframeSize{0, 0});
  if (!out.unadjusted.empty()) {  // where the scan is on that path, so that nothing of Adjust's bend goes with it
    Map was = map;
    was.trajectory = map.unadjusted;
    out.unadjusted.insert(out.unadjusted.begin() + long(k + 1), pointAt(scanPoses(was)[scan]));
  }
  out.accuracy.clear();  // there is none for the new node
  const Eigen::Isometry3d before = out.trajectory[k].transform().inverse(), node = out.trajectory[k + 1].transform().inverse();
  for (std::size_t i = 0; i < out.scans.size(); ++i) {
    auto& s = out.scans[i];
    if (s.after > k) {
      ++s.after;
    } else if (s.after == k) {
      if (i > scan) s.after = std::uint32_t(k + 1);
      s.pose = (i > scan ? node : before) * at[i];
    }
  }
  for (auto& l : out.landmarks)
    for (auto& s : l.seen)
      if (s.keyframe > k) ++s.keyframe;
  for (auto& l : out.loops)
    for (auto* n : {&l.now, &l.before})
      if (*n > k) ++*n;
  return out;
}

bool isInsertedNode(const Map& map, std::size_t node) {
  if (node == 0 || node >= map.trajectory.size() || map.sizes.size() != map.trajectory.size()) return false;
  if (map.sizes[node].corners + map.sizes[node].surfaces != 0) return false;
  return std::any_of(map.scans.begin(), map.scans.end(),
                     [&](const ScanPose& s) { return s.after + 1 == node && sameTime(s.timeNs, timeOf(map.trajectory[node])); });
}

Map removeNode(const Map& map, std::size_t node) {
  if (!isInsertedNode(map, node)) throw std::runtime_error("only a node that was inserted can be removed like this");
  const std::size_t k = node - 1;
  Map out = map;
  const Eigen::Isometry3d before = map.trajectory[k].transform().inverse();
  // The scans are chained as they were recorded, not taken from where the node is: it may have been dragged since.
  Eigen::Isometry3d inserted = Eigen::Isometry3d::Identity();
  for (auto& s : out.scans) {
    if (s.after == k && sameTime(s.timeNs, timeOf(map.trajectory[node]))) inserted = s.pose;
    if (s.after == node)
      s.pose = inserted * s.pose, s.after = std::uint32_t(k);
    else if (s.after > node)
      --s.after;
  }
  for (auto& l : out.landmarks)
    for (auto& s : l.seen) {
      if (s.keyframe == node) s.local = before * (map.trajectory[node].transform() * s.local);
      if (s.keyframe >= node) --s.keyframe;
    }
  out.loops.erase(
      std::remove_if(out.loops.begin(), out.loops.end(), [&](const LoopLink& l) { return l.now == node || l.before == node; }),
      out.loops.end());
  for (auto& l : out.loops)
    for (auto* n : {&l.now, &l.before})
      if (*n > node) --*n;
  out.trajectory.erase(out.trajectory.begin() + long(node));
  out.sizes.erase(out.sizes.begin() + long(node));
  if (!out.unadjusted.empty()) out.unadjusted.erase(out.unadjusted.begin() + long(node));
  out.accuracy.clear();
  return out;
}

}  // namespace lio_sam_offline
