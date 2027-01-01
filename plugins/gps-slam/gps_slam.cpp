#include "gps_slam.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace lio_sam_offline {

namespace {

// Earth-centered coordinates of a place on the WGS 84 ellipsoid.
Eigen::Vector3d earthCentered(const GnssFix& f) {
  constexpr double kA = 6378137.0, kE2 = 6.69437999014e-3, kRad = M_PI / 180;
  const double lat = f.latitude * kRad, lon = f.longitude * kRad;
  const double n = kA / std::sqrt(1 - kE2 * std::sin(lat) * std::sin(lat));
  return {(n + f.altitude) * std::cos(lat) * std::cos(lon), (n + f.altitude) * std::cos(lat) * std::sin(lon),
          (n * (1 - kE2) + f.altitude) * std::sin(lat)};
}
// East, north and up at `origin`.
Eigen::Matrix3d localAxes(const GnssFix& origin) {
  const double lat = origin.latitude * M_PI / 180, lon = origin.longitude * M_PI / 180;
  Eigen::Matrix3d m;
  m << -std::sin(lon), std::cos(lon), 0, -std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat),
      std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat);
  return m;
}

}  // namespace

std::vector<GpsPlace> gpsPlaces(const std::vector<GnssFix>& fixes, const std::vector<Keyframe>& keyframes, const Config& config) {
  std::vector<const GnssFix*> good;
  for (const auto& f : fixes)
    if (f.status >= 0 && std::isfinite(f.latitude) && std::isfinite(f.longitude) && std::isfinite(f.altitude) &&
        std::max(f.varianceEast, f.varianceNorth) <= config.gpsCovThreshold)
      good.push_back(&f);
  if (good.size() < 2 || keyframes.size() < 3) return {};
  const Eigen::Matrix3d axes = localAxes(*good.front());
  const Eigen::Vector3d origin = earthCentered(*good.front());

  // A fix that jumps away from those around it is wrong. Along a path, the middle of five fixes in a row is near the
  // third; drift moves all five, slowly, and is what GPS is there to show.
  std::vector<Eigen::Vector3d> places;
  for (const auto* f : good) places.push_back(axes * (earthCentered(*f) - origin));
  std::vector<const GnssFix*> steady;
  for (std::size_t i = 0; i < good.size(); ++i) {
    const std::size_t reach = std::min({std::size_t(2), i, good.size() - 1 - i});
    Eigen::Vector2d middle;
    for (int axis = 0; axis < 2; ++axis) {
      std::vector<double> around;
      for (std::size_t j = i - reach; j <= i + reach; ++j) around.push_back(places[j][axis]);
      std::nth_element(around.begin(), around.begin() + std::ptrdiff_t(reach), around.end());
      middle[axis] = around[reach];
    }
    const double sigma = std::sqrt(std::max(good[i]->varianceEast, good[i]->varianceNorth));
    if ((places[i].head<2>() - middle).norm() <= 3 * sigma + 1) steady.push_back(good[i]);
  }
  good = std::move(steady);
  if (good.size() < 2) return {};

  std::vector<GpsPlace> out;
  std::vector<Eigen::Vector3d> mapped;  // the same keyframes as `out`, where SLAM has them
  Eigen::Vector3d last = Eigen::Vector3d::Constant(1e300);
  std::size_t next = 0;
  for (std::size_t k = 0; k < keyframes.size(); ++k) {
    const std::int64_t t = keyframes[k].stampNs;
    while (next < good.size() && good[next]->stampNs < t) ++next;
    if (next == 0 || next == good.size()) continue;
    const GnssFix &a = *good[next - 1], &b = *good[next];
    if (b.stampNs - a.stampNs > 1'500'000'000) continue;  // a gap: what happened in it is not known
    const double share = double(t - a.stampNs) / double(std::max<std::int64_t>(1, b.stampNs - a.stampNs));
    const Eigen::Vector3d at = axes * ((1 - share) * earthCentered(a) + share * earthCentered(b) - origin);
    const Pose& p = keyframes[k].pose;
    const Eigen::Vector3d here(p.x, p.y, p.z);
    if ((here - last).norm() < config.gpsSampleDistance) continue;
    last = here;
    // A receiver that states no variance is taken to be good to a meter.
    const auto sigma = [&](double va, double vb) {
      const double v = (1 - share) * va + share * vb;
      return v > 0 ? std::max(0.01, std::sqrt(v)) : 1.0;
    };
    out.push_back({k,
                   at,
                   {sigma(a.varianceEast, b.varianceEast), sigma(a.varianceNorth, b.varianceNorth),
                    config.useGpsElevation ? sigma(a.varianceUp, b.varianceUp) : 1e6}});
    mapped.push_back(here);
  }
  if (out.size() < 3) return {};

  // Turn (heading only) and shift the fixes onto the path. The antenna's offset is turned with each keyframe.
  Eigen::Vector3d from = Eigen::Vector3d::Zero(), to = from;
  for (std::size_t i = 0; i < out.size(); ++i) {
    mapped[i] += (keyframes[out[i].keyframe].pose.transform().linear().cast<double>() * config.gpsAntenna);
    from += out[i].at / double(out.size()), to += mapped[i] / double(out.size());
  }
  double dot = 0, cross = 0;
  for (std::size_t i = 0; i < out.size(); ++i) {
    const Eigen::Vector3d a = out[i].at - from, b = mapped[i] - to;
    dot += a.x() * b.x() + a.y() * b.y(), cross += a.x() * b.y() - a.y() * b.x();
  }
  const Eigen::AngleAxisd turn(std::atan2(cross, dot), Eigen::Vector3d::UnitZ());
  for (auto& place : out) {
    const Pose& p = keyframes[place.keyframe].pose;
    place.at = turn * (place.at - from) + to - p.transform().linear().cast<double>() * config.gpsAntenna;
    if (!config.useGpsElevation) place.at.z() = p.z;
  }
  return out;
}

}  // namespace lio_sam_offline
