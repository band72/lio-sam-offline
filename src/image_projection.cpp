#include "lio_sam_offline/image_projection.hpp"

#include <pcl/common/transforms.h>

#include <cmath>

#include "lio_sam_offline/imu.hpp"

namespace lio_sam_offline {
namespace {

// The sensor's rotation since the first IMU sample of the scan, from the gyroscope.
struct RotationTrack {
  std::vector<double> time;
  std::vector<Eigen::Vector3d> angle;

  void add(double t, const Eigen::Vector3d& rate) {
    angle.push_back(time.empty() ? Eigen::Vector3d::Zero().eval() : (angle.back() + rate * (t - time.back())).eval());
    time.push_back(t);
  }

  Eigen::Affine3f at(double t) const {
    std::size_t next = 0;
    while (next + 1 < time.size() && t >= time[next]) ++next;
    Eigen::Vector3f a = angle[next].cast<float>();
    if (t <= time[next] && next > 0) {
      const double span = time[next] - time[next - 1];
      const double front = (t - time[next - 1]) / span, back = (time[next] - t) / span;
      a = (angle[next] * front + angle[next - 1] * back).cast<float>();
    }
    return pcl::getTransformation(0, 0, 0, a.x(), a.y(), a.z());
  }
};

// Moves points to where the sensor would have seen them at the start of the scan. Points in order of time.
class Straightener {
 public:
  Straightener(RotationTrack rotation, double start, const Eigen::Vector3f& velocity)
      : rotation_(std::move(rotation)), start_(start), velocity_(velocity) {}
  Eigen::Vector3f operator()(const LidarPoint& p) {
    const Eigen::Affine3f now = rotation_.at(start_ + p.time);
    if (!toStart_) toStart_ = now.inverse();
    const Eigen::Affine3f m = *toStart_ * now;
    return Eigen::Vector3f(m(0, 0) * p.x + m(0, 1) * p.y + m(0, 2) * p.z + m(0, 3),
                           m(1, 0) * p.x + m(1, 1) * p.y + m(1, 2) * p.z + m(1, 3),
                           m(2, 0) * p.x + m(2, 1) * p.y + m(2, 2) * p.z + m(2, 3)) +
           velocity_ * p.time;
  }

 private:
  RotationTrack rotation_;
  double start_;
  Eigen::Vector3f velocity_;
  std::optional<Eigen::Affine3f> toStart_;
};

}  // namespace

bool ImageProjection::prepare(const LidarScan& scan) {
  if (scan.points.empty() || imu_.empty()) return false;
  const double start = toSeconds(scan.stampNs), end = start + scan.points.back().time;
  if (toSeconds(imu_.front().stampNs) > start || toSeconds(imu_.back().stampNs) < end) return false;
  while (!imu_.empty() && toSeconds(imu_.front().stampNs) < start - 0.01) imu_.pop_front();
  return true;
}

std::optional<MapCloud> ImageProjection::straighten(const LidarScan& scan, const Eigen::Vector3f& velocity) {
  if (!prepare(scan)) return std::nullopt;
  const double start = toSeconds(scan.stampNs), end = start + scan.points.back().time;
  RotationTrack rotation;
  for (const auto& sample : imu_) {
    const double t = toSeconds(sample.stampNs);
    if (t > end + 0.01) break;
    rotation.add(t, sample.angularVelocity);
  }
  if (rotation.time.size() < 2) return std::nullopt;
  Straightener straight(std::move(rotation), start, velocity);
  MapCloud out;
  out.reserve(scan.points.size());
  for (const auto& p : scan.points) {
    const float distance = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    if (!(distance >= config_.lidarMinRange && distance <= config_.lidarMaxRange)) continue;
    pcl::PointXYZI q;
    q.getVector3fMap() = straight(p);
    q.intensity = p.intensity;
    out.push_back(q);
  }
  return out;
}

std::optional<ProjectedScan> ImageProjection::project(const LidarScan& scan, const Eigen::Vector3f& velocity) {
  if (!prepare(scan)) return std::nullopt;
  const double start = toSeconds(scan.stampNs), end = start + scan.points.back().time;

  ProjectedScan out;
  out.stampNs = scan.stampNs;

  RotationTrack rotation;
  const ImuSample* attitude = imu_.empty() ? nullptr : &imu_.front();
  for (const auto& sample : imu_) {
    const double t = toSeconds(sample.stampNs);
    if (t <= start) attitude = &sample;
    if (t > end + 0.01) break;
    rotation.add(t, sample.angularVelocity);
  }
  if (attitude) out.imuRollPitchYaw = rollPitchYaw(attitude->orientation).cast<float>();
  out.imuAvailable = rotation.time.size() > 1;

  const int rings = config_.N_SCAN, columns = config_.Horizon_SCAN;
  const float degreesPerColumn = 360.0 / float(columns);
  std::vector<float> range(std::size_t(rings) * columns, -1.0f);  // -1: empty cell
  MapCloud image;
  image.resize(range.size());
  std::vector<int> filled(rings, 0);  // Livox: points so far on each line
  const bool spinning = config_.sensor != SensorType::Livox;
  Straightener straight(std::move(rotation), start, velocity);
  for (const auto& p : scan.points) {
    const float distance = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    if (!(distance >= config_.lidarMinRange && distance <= config_.lidarMaxRange)) continue;
    if (p.ring >= rings || p.ring % config_.downsampleRate != 0) continue;
    int column;
    if (spinning) {
      const float degrees = std::atan2(p.x, p.y) * 180 / M_PI;
      column = -std::round((degrees - 90.0) / degreesPerColumn) + columns / 2;
      if (column >= columns) column -= columns;
    } else {
      // A Livox beam draws a curve that crosses itself, so direction does not order its points. Time does.
      column = filled[p.ring]++;
    }
    if (column < 0 || column >= columns) continue;
    const std::size_t cell = std::size_t(p.ring) * columns + column;
    if (range[cell] >= 0) continue;  // the first point in a cell wins
    range[cell] = distance;

    auto& q = image[cell];
    q.x = p.x, q.y = p.y, q.z = p.z, q.intensity = p.intensity;
    if (out.imuAvailable) q.getVector3fMap() = straight(p);
  }

  for (int ring = 0; ring < rings; ++ring) {
    out.ringBegin.push_back(static_cast<int>(out.cloud.size()));
    for (int column = 0; column < columns; ++column) {
      const std::size_t cell = std::size_t(ring) * columns + column;
      if (range[cell] < 0) continue;
      out.column.push_back(column);
      out.range.push_back(range[cell]);
      out.cloud.push_back(image[cell]);
    }
  }
  out.ringBegin.push_back(static_cast<int>(out.cloud.size()));
  return out;
}

}  // namespace lio_sam_offline
