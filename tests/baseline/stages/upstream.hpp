#pragma once
// LIO-SAM-V2's stages behind plain types, so that its headers and ours never meet.
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace upstream {

using Point = std::array<float, 4>;  // x y z intensity
using Pose = std::array<float, 6>;   // roll pitch yaw x y z

struct RawPoint {
  float x, y, z, intensity;
  std::uint16_t ring;
  float time;
};
struct RawImu {
  std::int64_t stampNs;
  std::array<double, 4> orientation;  // x y z w
  std::array<double, 3> angularVelocity, linearAcceleration;
};

struct FrontOutput {
  std::vector<Point> cloud, corners, surfaces;
  std::array<float, 3> rollPitchYaw;
};
class Front {
 public:
  explicit Front(const std::string& params);
  void addImu(const RawImu& sample);
  bool process(std::int64_t stampNs, const std::vector<RawPoint>& points, FrontOutput& out);

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

struct MapInput {
  std::int64_t stampNs;
  bool imuAvailable, predictionAvailable;
  std::array<float, 3> rollPitchYaw;
  Pose predicted;
  std::vector<Point> corners, surfaces;
};
struct MapKeyframe {
  Pose pose;
  std::vector<Point> corners, surfaces;
};
class Mapping {
 public:
  explicit Mapping(const std::string& params);
  // Replaces upstream's state with ours. `added` are the keyframes new since the last call.
  void adopt(const std::vector<MapKeyframe>& added, const std::vector<Pose>& all, const Pose& current);
  Pose process(const MapInput& input);  // the scan-matching result
  std::size_t keyframes() const;

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

class Preintegration {
 public:
  explicit Preintegration(const std::string& params);
  void addImu(const RawImu& sample);
  void correct(std::int64_t stampNs, const Pose& pose);
  bool ready() const;
  Pose latest() const;  // at the newest IMU sample

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

}  // namespace upstream
