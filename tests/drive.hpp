#pragma once
// A drive known at every moment, near Munich: 300 s along a winding road at changing speed.
#include <Eigen/Geometry>
#include <cmath>
#include <random>

#include "coordinates.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "map_maker.hpp"
#include "track.hpp"

namespace lio_sam_offline {

constexpr double kDriveStart = 1600000000, kDriveSeconds = 300;  // Sunday, 2020-09-13
constexpr int kDriveSystem = 32632;                              // WGS 84 / UTM zone 32N
inline const Eigen::Vector3d kDriveOrigin{691000, 5335000, 500};

// Relative to kDriveOrigin; attitude too.
inline TrajectoryPoint driveAt(double seconds) {
  const auto place = [](double s) {
    const double way = 5 * s + 12 * std::sin(s / 9);  // meters, 3.7 to 6.3 m/s
    return Eigen::Vector3d(way * 0.8, 60 * std::sin(way / 90) + 0.3 * way, 4 * std::sin(way / 130));
  };
  const Eigen::Vector3d ahead = place(seconds + 0.01) - place(seconds - 0.01);
  return {kDriveStart + seconds,
          place(seconds),
          {0.02 * std::sin(seconds / 5), -std::atan2(ahead.z(), ahead.head<2>().norm()), std::atan2(ahead.y(), ahead.x())},
          std::llround((kDriveStart + seconds) * 1e9)};
}

// A map of it, one keyframe per second. `drift` meters of sideways and upward error per 100 m grow from the start.
inline Map driveMap(double drift = 0, bool placed = true) {
  std::vector<TrajectoryPoint> path;
  double way = 0;
  for (int s = 0; s <= int(kDriveSeconds); ++s) {
    auto p = driveAt(s);
    if (s > 0) way += (p.position - driveAt(s - 1).position).norm();
    p.position += drift * way / 100 * Eigen::Vector3d(-0.4, 0.8, 0.4);
    path.push_back(p);
  }
  if (!placed) {  // as SLAM starts: at 0, 0, 0, heading along x
    const Eigen::Vector3d first = path[0].position;
    const double yaw = path[0].rollPitchYaw.z();
    for (auto& p : path) {
      p.position = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()) * (p.position - first);
      p.rollPitchYaw.z() -= yaw;
    }
  }
  Map map = makeMap(path, {{0, 2, 0}}, {{1, 0, 0}, {0, 0, 1}});
  if (placed) map.origin = kDriveOrigin, map.epsg = kDriveSystem;
  return map;
}

// What a GNSS/INS processor says of the point `lever` on the vehicle.
inline Track driveTrack(double interval = 0.1, double noise = 0, const Eigen::Vector3d& lever = Eigen::Vector3d::Zero()) {
  Track t;
  t.frame = Track::Grid, t.epsg = kDriveSystem, t.attitude = true;
  std::mt19937 random(7);
  std::normal_distribution<double> error(0, 1);
  for (int i = -20; i * interval <= kDriveSeconds + 2; ++i) {
    const auto at = driveAt(i * interval);
    TrackPoint p;
    p.time = at.time, p.position = at.transform() * lever + kDriveOrigin, p.rollPitchYaw = at.rollPitchYaw;
    for (int k = 0; k < 3; ++k) p.position[k] += noise * error(random);
    t.points.push_back(p);
  }
  return t;
}

}  // namespace lio_sam_offline
