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

}  // namespace lio_sam_offline
