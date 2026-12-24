#pragma once
#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace lio_sam_offline {

enum class SensorType { Velodyne, Ouster, Livox };

struct ImuSample {
  std::int64_t stampNs = 0;
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d angularVelocity = Eigen::Vector3d::Zero(), linearAcceleration = Eigen::Vector3d::Zero();
};

struct LidarPoint {
  float x, y, z, intensity;
  std::uint16_t ring;
  float time;  // seconds after LidarScan::stampNs
};

struct LidarScan {
  std::int64_t stampNs = 0;
  std::vector<LidarPoint> points;  // in the order measured
  SensorType sensor = SensorType::Velodyne;
};

struct GnssFix {
  std::int64_t stampNs = 0;
  int status = -1;  // < 0: no fix
  double latitude = 0, longitude = 0, altitude = 0;
};

// Decode ROS 2 CDR payloads. Throw std::runtime_error on truncated or unusable data.
ImuSample decodeImu(const std::byte* data, std::size_t size);
LidarScan decodePointCloud2(const std::byte* data, std::size_t size);  // of any make in plugins/sensors
GnssFix decodeNavSatFix(const std::byte* data, std::size_t size);

}  // namespace lio_sam_offline
