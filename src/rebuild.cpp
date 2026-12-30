#include "lio_sam_offline/rebuild.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>

#include "../plugins/sensors/sensors.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/image_projection.hpp"
#include "lio_sam_offline/imu.hpp"
#include "platform.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Isometry3d;

struct ScanPlace {
  std::int64_t timeNs;
  std::uint32_t keyframe;  // that its points belong to
  Isometry3d pose;         // sensor to map
  bool isKeyframe;
};

std::int64_t timeOf(const TrajectoryPoint& p) { return p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9); }

// Every scan with a place on the path, in order of time.
std::vector<ScanPlace> placesOf(const Map& map) {
  std::vector<ScanPlace> out;
  const auto& path = map.trajectory;
  for (std::size_t k = 0; k < path.size(); ++k) out.push_back({timeOf(path[k]), std::uint32_t(k), path[k].transform(), true});
  for (auto from = map.scans.begin(); from != map.scans.end();) {
    const std::size_t k = from->after;
    auto to = from;
    while (to != map.scans.end() && to->after == k) ++to;
    if (k < path.size()) {
      // Adjusting moved the next keyframe otherwise than this one: that is spread over the scans between them, as trackOf() does.
      const auto& last = *(to - 1);
      const bool meets = k + 1 < path.size() && std::abs(last.timeNs - timeOf(path[k + 1])) < 1000;
      const Isometry3d left =
          meets ? last.pose.inverse() * path[k].transform().inverse() * path[k + 1].transform() : Isometry3d::Identity();
      const Eigen::AngleAxisd turn(left.linear());
      const double begin = double(timeOf(path[k])), span = double(last.timeNs) - begin;
      for (auto s = from; s != (meets ? to - 1 : to); ++s) {
        const double part = span > 0 ? (double(s->timeNs) - begin) / span : 0;
        const Isometry3d share =
            Eigen::Translation3d(part * left.translation()) * Eigen::AngleAxisd(part * turn.angle(), turn.axis());
        out.push_back({s->timeNs, std::uint32_t(k), path[k].transform() * s->pose * share, false});
      }
    }
    from = to;
  }
  std::stable_sort(out.begin(), out.end(), [](const ScanPlace& a, const ScanPlace& b) { return a.timeNs < b.timeNs; });
  return out;
}

// How the scanner moved on from place i, in metres per second along its axes there.
Eigen::Vector3f velocityAt(const std::vector<ScanPlace>& places, std::size_t i) {
  constexpr double kFarApart = 1;  // seconds: too long to tell the speed at one end
  const auto between = [&](std::size_t a, std::size_t b) -> std::optional<Eigen::Vector3d> {
    const double t = double(places[b].timeNs - places[a].timeNs) * 1e-9;
    if (!(t > 0) || t > kFarApart) return std::nullopt;
    return (places[b].pose.translation() - places[a].pose.translation()) / t;
  };
  std::optional<Eigen::Vector3d> v;
  if (i + 1 < places.size()) v = between(i, i + 1);
  if (!v && i > 0) v = between(i - 1, i);
  if (!v) return Eigen::Vector3f::Zero();
  return (places[i].pose.linear().transpose() * *v).cast<float>();
}

// The points kept so far. In each cube, the one measured from closest by.
class Thinned {
 public:
  Thinned(double spacing, std::size_t most) : spacing_(spacing), most_(most) {
    if (spacing_ > 0) slots_.assign(std::size_t{1} << 20, kEmpty);
  }

  void add(const Eigen::Vector3f& at, float intensity, float range, std::uint32_t keyframe) {
    if (spacing_ > 0) {
      const Cube cube = cubeOf(at);
      std::size_t slot = find(cube);
      if (slots_[slot] != kEmpty) {
        Kept& other = kept_[slots_[slot]];
        if (range < other.range) other = {at, intensity, range, keyframe};
        return;
      }
      if (2 * (kept_.size() + 1) > slots_.size()) grow(), slot = find(cube);
      slots_[slot] = std::uint32_t(kept_.size());
    }
    if (kept_.size() >= most_)
      throw std::runtime_error("more than " + std::to_string(most_ / 1000000) +
                               " million points do not fit in this computer's memory; choose a larger spacing");
    kept_.push_back({at, intensity, range, keyframe});
  }
  std::size_t size() const { return kept_.size(); }

  // As a map holds them: keyframe by keyframe.
  void into(Map& map) const {
    map.sizes.assign(map.trajectory.size(), {0, 0});
    for (const auto& k : kept_) ++map.sizes[k.keyframe].surfaces;
    std::vector<std::size_t> next(map.sizes.size(), 0);
    for (std::size_t k = 1; k < next.size(); ++k) next[k] = next[k - 1] + map.sizes[k - 1].surfaces;
    map.cloud.reset(new MapCloud);
    map.cloud->resize(kept_.size());
    for (const auto& k : kept_) {
      auto& p = (*map.cloud)[next[k.keyframe]++];
      p.getVector3fMap() = k.at;
      p.intensity = k.intensity;
    }
  }

 private:
  struct Kept {
    Eigen::Vector3f at;
    float intensity, range;
    std::uint32_t keyframe;
  };
  using Cube = Eigen::Matrix<std::int64_t, 3, 1>;
  static constexpr std::uint32_t kEmpty = std::numeric_limits<std::uint32_t>::max();

  Cube cubeOf(const Eigen::Vector3f& p) const {
    return (p.cast<double>() / spacing_).array().floor().matrix().cast<std::int64_t>();
  }
  // Where this cube is in the table, or would go.
  std::size_t find(const Cube& c) const {
    std::uint64_t h = std::uint64_t(c.x()) * 0x9E3779B97F4A7C15u ^ std::uint64_t(c.y()) * 0xC2B2AE3D27D4EB4Fu ^
                      std::uint64_t(c.z()) * 0x165667B19E3779F9u;
    h ^= h >> 32, h *= 0xD6E8FEB86659FD93u, h ^= h >> 32;
    std::size_t slot = h & (slots_.size() - 1);
    while (slots_[slot] != kEmpty && cubeOf(kept_[slots_[slot]].at) != c) slot = (slot + 1) & (slots_.size() - 1);
    return slot;
  }
  void grow() {
    slots_.assign(slots_.size() * 2, kEmpty);
    for (std::size_t i = 0; i < kept_.size(); ++i) slots_[find(cubeOf(kept_[i].at))] = std::uint32_t(i);
  }

  double spacing_;
  std::size_t most_;
  std::vector<Kept> kept_;
  std::vector<std::uint32_t> slots_;  // indices into kept_; a power of two of them
};

// While it works and to show the result, a point takes about this much.
constexpr double kBytesPerPoint = 160;
std::size_t pointsThatFit() {
  const double free = platform::availableMemory();
  return free > 0 ? std::size_t(std::clamp(0.8 * free / kBytesPerPoint, 1e6, 2e9)) : std::size_t(100000000);
}

}  // namespace

void checkRebuild(const RebuildOptions& o) {
  if (!(o.spacing == 0 || (o.spacing >= kFinestSpacing && o.spacing <= 100)))
    throw std::runtime_error("the spacing of the points must be 0, for every point, or from 0.005 to 100 metres");
}

Rebuilt rebuildMap(const Map& map, const std::string& bag, const Config& config, const RebuildOptions& options,
                   const std::function<bool(const RebuildProgress&)>& onProgress) {
  checkRebuild(options);
  if (map.trajectory.empty()) throw std::runtime_error("this map has no path to put the scans on");
  auto places = placesOf(map);
  std::vector<Eigen::Vector3f> velocities;
  for (std::size_t i = 0; i < places.size(); ++i) velocities.push_back(velocityAt(places, i));
  // Older maps kept only a rounded time.
  constexpr std::int64_t kSame = 1000;
  std::size_t next = 0, wanted = 0;
  for (const auto& p : places) wanted += options.everyScan || p.isKeyframe;

  Thinned kept(options.spacing, options.mostPoints ? options.mostPoints : pointsThatFit());
  ImuPreparer prepare(config);
  ImageProjection projection(config);
  Rebuilt out;
  struct Waiting {
    LidarScan scan;
    std::size_t place;
  };
  std::deque<Waiting> waiting;
  std::int64_t lastImuNs = std::numeric_limits<std::int64_t>::min();
  const auto place = [&](const Waiting& w) {
    const auto cloud = projection.straighten(w.scan, velocities[w.place]);
    if (!cloud) return;
    const auto& at = places[w.place];
    const Eigen::Isometry3f pose = at.pose.cast<float>();
    for (const auto& p : *cloud) kept.add(pose * p.getVector3fMap(), p.intensity, p.getVector3fMap().norm(), at.keyframe);
    out.measured += cloud->size();
    ++out.scans;
  };
  const auto placeReady = [&] {  // as Mapper does: once IMU data reaches the scan's last point
    while (!waiting.empty() &&
           toSeconds(lastImuNs) >= toSeconds(waiting.front().scan.stampNs) + waiting.front().scan.points.back().time)
      place(waiting.front()), waiting.pop_front();
  };

  struct Done {};
  RebuildProgress progress{0, countMessages(bag, config.pointCloudTopic), 0, 0};
  std::size_t strangers = 0;  // scans in a row, while the path goes on, that it does not know
  BagHandlers handlers;
  handlers.lidarTopic = config.pointCloudTopic;
  handlers.imuTopic = config.imuTopic;
  handlers.onImu = [&](const ImuSample& raw) {
    const ImuSample sample = prepare(raw);
    projection.addImu(sample);
    lastImuNs = sample.stampNs;
    placeReady();
    if (next >= places.size() && waiting.empty()) throw Done{};
  };
  handlers.onLidar = [&](const LidarScan& scan) {
    while (next < places.size() && places[next].timeNs < scan.stampNs - kSame) ++next;
    if (next < places.size() && std::abs(places[next].timeNs - scan.stampNs) <= kSame) {
      checkSensor(scan, config);
      if (!scan.points.empty() && (options.everyScan || places[next].isKeyframe)) waiting.push_back({scan, next});
      ++next, strangers = 0;
      placeReady();
    } else if (scan.stampNs > places.front().timeNs) {
      ++strangers;
    }
    if (out.scans == 0 && waiting.empty() && strangers > 200)
      throw std::runtime_error("this is not the recording that the map was made from: their scans are at other times");
    ++progress.scansRead;
    progress.stampNs = scan.stampNs;
    progress.points = kept.size();
    if (onProgress && !onProgress(progress)) throw std::runtime_error("Stopped. The map is as it was.");
  };
  try {
    readBag(bag, handlers);
  } catch (const Done&) {
  }
  placeReady();
  if (out.scans == 0)
    throw std::runtime_error("this is not the recording that the map was made from: none of the map's scans are in it");
  if (kept.size() == 0) throw std::runtime_error("no points are within the range of the settings");
  out.missing = wanted - std::min(wanted, out.scans);
  out.map = map;
  kept.into(out.map);
  for (auto& l : out.map.landmarks)
    for (auto& s : l.seen) s.beforeRebuild = true;
  out.map.rebuilt = RebuildRecord{options.spacing, options.everyScan, out.scans, out.missing};
  return out;
}

std::string describe(const Rebuilt& r) {
  std::string out = "All points were read again from the recording and put along the path: " + std::to_string(r.scans) +
                    " scans, " + std::to_string(r.missing) + " that could not be read, " +
                    std::to_string(r.map.cloud ? r.map.cloud->size() : 0) + " of " + std::to_string(r.measured) + " points kept";
  if (const auto& how = r.map.rebuilt) {
    if (!how->everyScan) out += ", keyframes only";
    out += how->spacing > 0 ? format(", one in each cube with sides of %g m", how->spacing) : std::string(", not thinned");
  }
  return out;
}

}  // namespace lio_sam_offline
