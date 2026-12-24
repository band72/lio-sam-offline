#include "lio_sam_offline/gnss.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace lio_sam_offline {

std::vector<TrajectoryPoint> toLocalTrack(const std::vector<GnssFix>& fixes) {
  constexpr double kA = 6378137.0, kE2 = 6.69437999014e-3, kRad = M_PI / 180;  // WGS84
  std::vector<TrajectoryPoint> track;
  const GnssFix* origin = nullptr;
  double metresEast = 0, metresNorth = 0;  // per radian at the origin
  for (const auto& f : fixes) {
    if (f.status < 0 || !std::isfinite(f.latitude) || !std::isfinite(f.longitude) || !std::isfinite(f.altitude)) continue;
    if (!origin) {
      origin = &f;
      const double s = std::sin(f.latitude * kRad), w = std::sqrt(1 - kE2 * s * s);
      metresEast = kA / w * std::cos(f.latitude * kRad);
      metresNorth = kA * (1 - kE2) / (w * w * w);
    }
    track.push_back({static_cast<double>(f.stampNs) * 1e-9,
                     {(f.longitude - origin->longitude) * kRad * metresEast,
                      (f.latitude - origin->latitude) * kRad * metresNorth, f.altitude - origin->altitude}});
  }
  return track;
}

std::vector<TrajectoryPoint> fitTrack(const std::vector<TrajectoryPoint>& track,
                                      const std::vector<TrajectoryPoint>& trajectory) {
  std::vector<Eigen::Vector3d> from, to;
  for (const auto& p : track) {
    const auto next = std::lower_bound(trajectory.begin(), trajectory.end(), p.time,
                                       [](const TrajectoryPoint& a, double t) { return a.time < t; });
    if (next == trajectory.end() || (next == trajectory.begin() && next->time != p.time)) continue;
    Eigen::Vector3d at = next->position;
    if (next->time != p.time) {
      const auto prev = next - 1;
      at = prev->position + (p.time - prev->time) / (next->time - prev->time) * (next->position - prev->position);
    }
    from.push_back(p.position);
    to.push_back(at);
  }
  if (from.size() < 3) return {};

  Eigen::Vector3d fromMean = Eigen::Vector3d::Zero(), toMean = fromMean;
  for (std::size_t i = 0; i < from.size(); ++i) fromMean += from[i], toMean += to[i];
  fromMean /= static_cast<double>(from.size());
  toMean /= static_cast<double>(to.size());
  double dot = 0, cross = 0;
  for (std::size_t i = 0; i < from.size(); ++i) {
    const Eigen::Vector3d a = from[i] - fromMean, b = to[i] - toMean;
    dot += a.x() * b.x() + a.y() * b.y();
    cross += a.x() * b.y() - a.y() * b.x();
  }
  const Eigen::AngleAxisd turn(std::atan2(cross, dot), Eigen::Vector3d::UnitZ());
  std::vector<TrajectoryPoint> out = track;
  for (auto& p : out) p.position = turn * (p.position - fromMean) + toMean;
  return out;
}

}  // namespace lio_sam_offline
