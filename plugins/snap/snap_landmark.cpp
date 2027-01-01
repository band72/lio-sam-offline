#include "snap_landmark.hpp"

#include "shapes.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lio_sam_offline {
namespace {

using P = Eigen::Vector2d;

// Which keyframe each point of the map came from: all keyframes' corners in order, then all their surfaces.
class Origins {
 public:
  explicit Origins(const std::vector<KeyframeSize>& sizes) : keyframes_(sizes.size()), ends_(2 * sizes.size()) {
    std::size_t end = 0;
    for (std::size_t k = 0; k < keyframes_; ++k) ends_[k] = end += sizes[k].corners;
    for (std::size_t k = 0; k < keyframes_; ++k) ends_[keyframes_ + k] = end += sizes[k].surfaces;
  }
  std::size_t points() const { return ends_.back(); }
  std::size_t of(std::size_t point) const {
    return std::size_t(std::upper_bound(ends_.begin(), ends_.end(), point) - ends_.begin()) % keyframes_;
  }

 private:
  std::size_t keyframes_;
  std::vector<std::size_t> ends_;
};

P flat(const pcl::PointXYZI& p) { return P(p.x, p.y); }

// The part of the path that belongs to one visit of a place.
struct Visit {
  std::size_t first, last;
  double distance;  // metres, where it came closest
  bool has(std::size_t keyframe) const { return keyframe >= first && keyframe <= last; }
};

double distanceTo(const std::vector<TrajectoryPoint>& path, std::size_t keyframe, const P& at) {
  return (path[keyframe].position.head<2>() - at).norm();
}

// The visit of `at` to which keyframe `seen` belongs: around where it came closest.
Visit visitOf(const std::vector<TrajectoryPoint>& path, std::size_t seen, const P& at) {
  constexpr double kSearch = 60, kVisit = 30;  // metres along the path, each way
  const auto around = [&](std::size_t middle, double length) {
    std::size_t first = middle, last = middle;
    const auto step = [&](std::size_t k) { return (path[k + 1].position - path[k].position).norm(); };
    for (double left = length; first > 0 && (left -= step(first - 1)) >= 0;) --first;
    for (double left = length; last + 1 < path.size() && (left -= step(last)) >= 0;) ++last;
    return std::pair{first, last};
  };
  const auto [first, last] = around(seen, kSearch);
  std::size_t closest = seen;
  for (std::size_t k = first; k <= last; ++k)
    if (distanceTo(path, k, at) < distanceTo(path, closest, at)) closest = k;
  const auto [from, to] = around(closest, kVisit);
  return {std::min(from, seen), std::max(to, seen), distanceTo(path, closest, at)};  // with the scan that was pointed at
}

// Of the ground at the foot of something: the lowest height where there are several points, as a single one can be wrong.
std::optional<double> lowest(std::vector<float> heights) {
  constexpr std::size_t kFewest = 5;
  constexpr float kBand = 0.1f;
  std::sort(heights.begin(), heights.end());
  for (std::size_t i = 0; i + kFewest <= heights.size(); ++i) {
    if (heights[i + kFewest - 1] > heights[i] + kBand) continue;
    const auto end = std::upper_bound(heights.begin(), heights.end(), heights[i] + kBand) - heights.begin();
    return heights[(i + std::size_t(end)) / 2];
  }
  return std::nullopt;
}

}  // namespace

std::optional<SnappedLandmark> snapLandmark(const Map& map, const Eigen::Vector2d& at, double reach,
                                            const std::function<bool(std::size_t)>& shown) {
  if (!map.cloud) return std::nullopt;
  // A LAS file has no scans: all of its points count as one, and there is no path to tell visits apart by.
  const bool scanned = !map.las;
  if (scanned && (map.sizes.empty() || map.sizes.size() != map.trajectory.size())) return std::nullopt;
  const Origins origins(scanned ? map.sizes : std::vector<KeyframeSize>{{0, std::uint32_t(map.cloud->size())}});
  if (origins.points() != map.cloud->size()) return std::nullopt;

  // Only what is near, as the whole map is large: as far as snapTo() looks.
  constexpr double kAround = 6;
  MapCloud cloud;
  std::vector<std::size_t> from;  // which keyframe
  std::vector<bool> visible;
  std::vector<float> all;
  for (std::size_t i = 0; i < map.cloud->size(); ++i) {
    const auto& p = (*map.cloud)[i];
    if (!((flat(p) - at).squaredNorm() <= (reach + kAround) * (reach + kAround))) continue;
    cloud.push_back(p), from.push_back(origins.of(i)), visible.push_back(shown(i));
    all.push_back(p.z);
  }
  const float ground = shapes::groundOf(std::move(all));
  const auto find = [&](const Visit* visit) {
    auto s = snapTo(at, reach, {}, cloud, [&](std::size_t i) { return visible[i] && (!visit || visit->has(from[i])); });
    if (s && s->kind != SnapKind::Corner && s->kind != SnapKind::Centre) s.reset();
    return s;
  };
  auto snap = find(nullptr);
  if (!snap) return std::nullopt;

  // What was pointed at is the nearest thing that stands there, and it tells which visit is meant.
  const auto nearest = [&](const P& to, const auto& counts) {
    constexpr float kStanding = 0.5f;
    std::optional<std::size_t> best;
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < cloud.size(); ++i)
      if (const double d = (flat(cloud[i]) - to).squaredNorm(); d < least && cloud[i].z >= ground + kStanding && counts(i))
        least = d, best = i;
    return best;
  };
  const auto& path = map.trajectory;
  Visit visit{0, 0, 0};
  if (scanned) {
    const auto pointed = nearest(at, [&](std::size_t i) { return visible[i]; });
    if (!pointed) return std::nullopt;
    visit = visitOf(path, from[*pointed], at);
    auto alone = find(&visit);
    // Seen from far away it is less exact. If a closer visit shows it in the same place, that one is better.
    constexpr double kCloser = 10, kSame = 0.1;  // metres
    std::size_t closest = 0;
    for (std::size_t k = 0; k < path.size(); ++k)
      if (distanceTo(path, k, at) < distanceTo(path, closest, at)) closest = k;
    if (const Visit closer = visitOf(path, closest, at); closer.distance + kCloser < visit.distance)
      if (const auto better = find(&closer); better && (!alone || (better->at - alone->at).norm() <= kSame))
        visit = closer, alone = better;
    // All visits count together where this one did not see enough, such as only one of the walls.
    if (alone) snap = alone;
  }
  const auto inVisit = [&](std::size_t i) { return visit.has(from[i]); };

  // Hidden points count here: the height slice may leave out the ground.
  const auto touching = nearest(snap->at, inVisit);
  if (!touching) return std::nullopt;
  const double rim = (flat(cloud[*touching]) - snap->at).norm();
  std::optional<double> foot;
  for (const double wide : {0.5, 1.5}) {
    if (foot) break;
    std::vector<float> heights;
    for (std::size_t i = 0; i < cloud.size(); ++i)
      if (inVisit(i) && (flat(cloud[i]) - snap->at).norm() <= rim + wide) heights.push_back(cloud[i].z);
    foot = lowest(std::move(heights));
  }
  SnappedLandmark out{};
  out.kind = snap->kind;
  out.at = {snap->at.x(), snap->at.y(), foot.value_or(cloud[*touching].z)};
  if (!scanned) {
    out.seen = {0, Eigen::Vector3d::Zero()};  // nothing that a landmark could be tied to
    return out;
  }
  out.seen.keyframe = from[*touching];
  const auto away = [&](std::size_t k) { return (path[k].position - out.at).norm(); };
  for (std::size_t i = 0; i < cloud.size(); ++i)
    if (inVisit(i) && (flat(cloud[i]) - snap->at).norm() <= rim + 0.1)
      if (const std::size_t k = from[i]; away(k) < away(out.seen.keyframe)) out.seen.keyframe = k;
  out.seen.local = path[out.seen.keyframe].transform().inverse() * out.at;
  return out;
}

}  // namespace lio_sam_offline
