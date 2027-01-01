#pragma once
// A spinning lidar inside a rectangular room, for stage tests.
#include <cmath>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

inline Config vlp16() {
  Config c;
  c.sensor = SensorType::Velodyne;
  c.N_SCAN = 16;
  c.Horizon_SCAN = 1800;
  c.lidarMinRange = 1.0f;
  return c;
}

inline ImuSample imuAt(double t, double yawRate = 0, double yaw = 0) {
  ImuSample s;
  s.stampNs = std::llround(t * 1e9);
  s.orientation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
  s.angularVelocity = {0, 0, yawRate};
  s.linearAcceleration = {0, 0, 9.8};
  return s;
}

// Walls at x = +-10 and y = +-6. The sensor turns at `yawRate` during the 0.1 s scan.
inline LidarScan roomScan(double start, double yawRate = 0) {
  LidarScan scan;
  scan.stampNs = std::llround(start * 1e9);
  for (int col = 0; col < 1800; ++col) {
    const double t = 0.1 * col / 1800, beam = -2 * M_PI * col / 1800 + 1e-4, heading = beam + yawRate * t;
    const double flat = std::min(10 / std::abs(std::cos(heading)), 6 / std::abs(std::sin(heading)));
    for (int ring = 0; ring < 16; ++ring) {
      const double up = (-15 + 2 * ring) * M_PI / 180;
      scan.points.push_back({float(flat * std::cos(beam)), float(flat * std::sin(beam)), float(flat * std::tan(up)), 1,
                             std::uint16_t(ring), float(t)});
    }
  }
  return scan;
}

// A closed box (x +-10, y +-6, z +-1) with a pillar, seen from (x, y) facing `yaw`.
// The sensor moves at `velocity`, meters per second in the box, during the 0.1 s scan.
inline LidarScan boxScan(double start, double x0, double y0, double yaw = 0, Eigen::Vector2d velocity = {0, 0}) {
  LidarScan scan;
  scan.stampNs = std::llround(start * 1e9);
  for (int col = 0; col < 1800; ++col) {
    const double beam = -2 * M_PI * col / 1800 + 1e-4, c = std::cos(beam + yaw), s = std::sin(beam + yaw);
    const double t = 0.1 * col / 1800, x = x0 + velocity.x() * t, y = y0 + velocity.y() * t;
    double wall = std::min(((c > 0 ? 10 : -10) - x) / c, ((s > 0 ? 6 : -6) - y) / s);
    const double px = 5 - x, py = 2 - y, along = px * c + py * s, off = px * s - py * c;  // pillar, 0.5 m radius
    if (along > 0 && std::abs(off) < 0.5) wall = std::min(wall, along - std::sqrt(0.25 - off * off));
    for (int ring = 0; ring < 16; ++ring) {
      const double rise = std::tan((-15 + 2 * ring) * M_PI / 180), flat = std::min(wall, 1 / std::abs(rise));
      scan.points.push_back(
          {float(flat * std::cos(beam)), float(flat * std::sin(beam)), float(flat * rise), 1, std::uint16_t(ring), float(t)});
    }
  }
  return scan;
}

// Settings suited to boxScan().
inline Config boxConfig() {
  Config c = vlp16();
  c.mappingProcessInterval = 0;
  c.odometrySurfLeafSize = c.mappingSurfLeafSize = 0.2f;
  c.mappingCornerLeafSize = 0.1f;
  c.edgeFeatureMinValidNum = 3;
  c.surroundingkeyframeAddingDistThreshold = 0.3f;
  return c;
}

}  // namespace lio_sam_offline
