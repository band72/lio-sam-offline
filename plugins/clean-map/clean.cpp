#include "clean.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace lio_sam_offline {

namespace {

constexpr int kAround = 360, kUp = 90;            // bins of 1 degree by 2
constexpr double kReach = 30, kApartSeconds = 2;  // of the positions that are asked about a place
constexpr std::size_t kAsked = 12, kThrough = 3;  // positions asked at most; that must see past it at least
constexpr double kVoxel = 0.3;                    // places are judged in cubes of this size

int binOf(const Eigen::Vector3d& local) {
  const double range = local.norm();
  const int a = std::clamp(int((std::atan2(local.y(), local.x()) + M_PI) * kAround / (2 * M_PI)), 0, kAround - 1);
  const int u = std::clamp(int((std::asin(local.z() / range) + M_PI / 2) * kUp / M_PI), 0, kUp - 1);
  return u * kAround + a;
}
std::int64_t keyOf(const Eigen::Vector3d& p) {
  const auto part = [](double v) { return std::int64_t(std::floor(v / kVoxel)) + (1 << 20); };
  return part(p.x()) << 42 | part(p.y()) << 21 | part(p.z());
}

}  // namespace

Cleaned cleanMap(const Map& map, const CleanOptions& options) {
  if (!map.cloud || map.sizes.empty() || map.sizes.size() != map.trajectory.size())
    throw std::runtime_error("the map does not record which position each point was seen from, so it cannot be cleaned");
  const std::size_t positions = map.sizes.size();
  std::vector<std::size_t> corners{0}, surfaces;
  for (const auto& s : map.sizes) corners.push_back(corners.back() + s.corners);
  surfaces.push_back(corners.back());
  for (const auto& s : map.sizes) surfaces.push_back(surfaces.back() + s.surfaces);
  if (surfaces.back() != map.cloud->size()) throw std::runtime_error("the map's points do not match its positions");
  const auto eachOf = [&](std::size_t k, const auto& f) {
    for (std::size_t i = corners[k]; i < corners[k + 1]; ++i) f(i);
    for (std::size_t i = surfaces[k]; i < surfaces[k + 1]; ++i) f(i);
  };
  const auto at = [&](std::size_t i) { return (*map.cloud)[i].getVector3fMap().cast<double>().eval(); };
  std::vector<Eigen::Isometry3d> toLocal;
  for (const auto& p : map.trajectory) toLocal.push_back(p.transform().inverse());

  std::vector<bool> gone(map.cloud->size(), false);
  for (std::size_t k = 0; k < positions; ++k)
    eachOf(k, [&](std::size_t i) {
      const Eigen::Vector3d p = toLocal[k] * at(i);
      if (inBox(options.selfBox, p.x(), p.y(), p.z())) gone[i] = true;
    });

  if (options.moving) {
    // How near each position saw anything, in every direction.
    constexpr float kNothing = std::numeric_limits<float>::infinity();
    std::vector<std::vector<float>> nearest(positions, std::vector<float>(kAround * kUp, kNothing));
    for (std::size_t k = 0; k < positions; ++k)
      eachOf(k, [&](std::size_t i) {
        if (gone[i]) return;
        const Eigen::Vector3d p = toLocal[k] * at(i);
        float& least = nearest[k][std::size_t(binOf(p))];
        least = std::min(least, float(p.norm()));
      });
    // The positions in squares of kReach, to find those near a place.
    const auto square = [](double x, double y) {
      return std::int64_t(std::uint64_t(std::int64_t(std::floor(x / kReach))) << 32) ^
             std::int64_t(std::uint32_t(std::int32_t(std::floor(y / kReach))));
    };
    std::unordered_map<std::int64_t, std::vector<std::size_t>> squares;
    for (std::size_t k = 0; k < positions; ++k)
      squares[square(map.trajectory[k].position.x(), map.trajectory[k].position.y())].push_back(k);

    std::unordered_map<std::int64_t, bool> judged;  // place and the position that saw it
    for (std::size_t k = 0; k < positions; ++k)
      eachOf(k, [&](std::size_t i) {
        if (gone[i]) return;
        const Eigen::Vector3d p = at(i);
        const std::int64_t key = keyOf(p) ^ (std::int64_t(map.trajectory[k].time / kApartSeconds) * 0x9E3779B97F4A7C15LL);
        if (const auto found = judged.find(key); found != judged.end()) {
          gone[i] = found->second;
          return;
        }
        std::vector<std::size_t> near;
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy) {
            const auto found = squares.find(square(p.x() + dx * kReach, p.y() + dy * kReach));
            if (found == squares.end()) continue;
            for (const std::size_t j : found->second)
              if (std::abs(map.trajectory[j].time - map.trajectory[k].time) > kApartSeconds &&
                  (map.trajectory[j].position - p).squaredNorm() < kReach * kReach)
                near.push_back(j);
          }
        std::sort(near.begin(), near.end());
        std::size_t through = 0, seen = 0;
        const std::size_t step = std::max<std::size_t>(1, near.size() / kAsked);
        for (std::size_t n = 0; n < near.size(); n += step) {
          const Eigen::Vector3d local = toLocal[near[n]] * p;
          const double range = local.norm(), margin = std::max(0.5, 0.05 * range);
          if (range < 1) continue;
          const int bin = binOf(local), a = bin % kAround, u = bin / kAround;
          // The bins around as well: past the edge of a thing is not through it.
          float least = kNothing;
          for (int du = -1; du <= 1; ++du)
            for (int da = -1; da <= 1; ++da) {
              const int uu = std::clamp(u + du, 0, kUp - 1), aa = (a + da + kAround) % kAround;
              const float r = nearest[near[n]][std::size_t(uu * kAround + aa)];
              if (std::abs(double(r) - range) <= margin) least = float(range);
              least = std::min(least, r);
            }
          if (least == kNothing) continue;  // nothing came back from there: not known
          if (double(least) > range + margin)
            ++through;
          else if (double(least) > range - margin)
            ++seen;
        }
        gone[i] = judged[key] = through >= kThrough && through > 2 * seen;
      });
  }

  Cleaned out;
  out.map = map;
  out.map.cloud.reset(new MapCloud);
  for (auto& s : out.map.sizes) s = {0, 0};
  for (int part = 0; part < 2; ++part) {
    const auto& starts = part ? surfaces : corners;
    for (std::size_t k = 0; k < positions; ++k)
      for (std::size_t i = starts[k]; i < starts[k + 1]; ++i)
        if (!gone[i]) {
          out.map.cloud->push_back((*map.cloud)[i]);
          ++(part ? out.map.sizes[k].surfaces : out.map.sizes[k].corners);
        }
  }
  out.removed = map.cloud->size() - out.map.cloud->size();
  return out;
}

}  // namespace lio_sam_offline
