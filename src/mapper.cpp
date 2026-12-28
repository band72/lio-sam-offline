#include "lio_sam_offline/mapper.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "../plugins/sensors/sensors.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/imu.hpp"

namespace lio_sam_offline {

Mapper::Mapper(const Config& config)
    : config_(config), prepare_(config), projection_(config), preintegration_(config), map_(config) {}

void Mapper::addImu(const ImuSample& raw) {
  const ImuSample sample = prepare_(raw);
  projection_.addImu(sample);
  preintegration_.addImu(sample);
  lastImuNs_ = sample.stampNs;
  processReady();
}

void Mapper::addScan(LidarScan scan) {
  checkSensor(scan, config_);
  if (scan.points.empty()) {
    ++skipped_;
    return;
  }
  waiting_.push_back(std::move(scan));
  processReady();
}

void Mapper::finish(bool complete) {
  processReady();
  skipped_ += waiting_.size();
  waiting_.clear();
  if (!complete || map_.keyframes().empty()) return;
  const auto end = [&] {
    const Pose& p = map_.keyframes().back().pose;
    return Eigen::Vector3d(p.x, p.y, p.z);
  };
  misclosure_ = map_.misclosure();
  const Eigen::Vector3d before = end();
  if (config_.loopClosureForce)
    forced_ = map_.forceClosure();
  else if (config_.misclosureDistribute)
    map_.distribute(config_.misclosure);
  misclosure_.corrected = before - end();
}

void Mapper::processReady() {
  // A scan can be corrected for motion once IMU data reaches its last point.
  while (!waiting_.empty() &&
         toSeconds(lastImuNs_) >= toSeconds(waiting_.front().stampNs) + waiting_.front().points.back().time) {
    process(waiting_.front());
    waiting_.pop_front();
  }
}

void Mapper::process(const LidarScan& scan) {
  // Until the speed is known, only rotation is corrected.
  const auto velocity = preintegration_.velocity(scan.stampNs, scan.stampNs + std::llround(scan.points.back().time * 1e9));
  const auto projected = projection_.project(scan, velocity.value_or(Eigen::Vector3f::Zero()));
  std::optional<MappingResult> result;
  if (projected) {
    MappingInput input;
    input.stampNs = scan.stampNs;
    input.features = extractFeatures(*projected, config_);
    input.imuAvailable = projected->imuAvailable;
    input.imuRollPitchYaw = projected->imuRollPitchYaw;
    input.predicted = preintegration_.predict(scan.stampNs);
    result = map_.add(input);
  }
  if (!result) {
    ++skipped_;
    return;
  }
  const auto& keyframes = map_.keyframes();
  // A new keyframe is placed from the one before it, both as they are now: a loop may just have moved them.
  if (const std::size_t before = keyframes.size() - (result->isKeyframe ? 1 : 0); before > 0) {
    const Eigen::Affine3f& from = keyframes[before - 1].pose.transform();
    const Eigen::Affine3d step = (from.inverse() * result->pose.transform()).cast<double>();
    scans_.push_back(
        {scan.stampNs, std::uint32_t(before - 1),
         Eigen::Isometry3d(Eigen::Translation3d(step.translation()) * Eigen::Quaterniond(step.linear()).normalized())});
  }
  preintegration_.correct(scan.stampNs, result->incremental, result->degenerate);
  ++mapped_;
}

void mapBag(const std::string& bag, const Config& config, Mapper& mapper,
            const std::function<bool(const RunProgress&)>& onProgress) {
  struct Stop {};
  RunProgress progress{0, countMessages(bag, config.pointCloudTopic), mapper, 0};
  BagHandlers handlers;
  handlers.lidarTopic = config.pointCloudTopic;
  handlers.imuTopic = config.imuTopic;
  handlers.onImu = [&](const ImuSample& sample) { mapper.addImu(sample); };
  handlers.onLidar = [&](const LidarScan& scan) {
    mapper.addScan(scan);
    ++progress.scansRead;
    progress.stampNs = scan.stampNs;
    if (onProgress && !onProgress(progress)) throw Stop{};
  };
  bool complete = true;
  try {
    readBag(bag, handlers);
  } catch (const Stop&) {
    complete = false;
  }
  mapper.finish(complete);
}

Map toMap(const Mapper& mapper) {
  Map map;
  map.cloud.reset(new MapCloud(mapper.globalMap()));
  if (map.cloud->empty()) throw std::runtime_error("no scans could be mapped");
  for (const auto& k : mapper.keyframes()) {
    map.trajectory.push_back(
        {toSeconds(k.stampNs), {k.pose.x, k.pose.y, k.pose.z}, {k.pose.roll, k.pose.pitch, k.pose.yaw}, k.stampNs});
    map.sizes.push_back({std::uint32_t(k.corners->size()), std::uint32_t(k.surfaces->size())});
  }
  map.scans = mapper.scans();
  map.units = mapper.units();
  map.misclosure = mapper.misclosure();
  for (const auto& l : mapper.loops()) map.loops.push_back({l.now, l.before});
  return map;
}

MapCloud::Ptr previewCloud(const Mapper& mapper, std::size_t maxPoints) {
  std::size_t total = 0;
  for (const auto& k : mapper.keyframes()) total += k.corners->size() + k.surfaces->size();
  const std::size_t every = std::max<std::size_t>(1, (total + maxPoints - 1) / maxPoints);
  MapCloud::Ptr out(new MapCloud);
  std::size_t i = 0;
  for (const auto part : {&Keyframe::corners, &Keyframe::surfaces})
    for (const auto& k : mapper.keyframes()) {
      const Eigen::Affine3f pose = k.pose.transform();
      for (const auto& p : *(k.*part)) {
        if (i++ % every != 0) continue;
        out->push_back(p);
        out->back().getVector3fMap() = pose * p.getVector3fMap();
      }
    }
  return out;
}

void saveMapFolder(const std::string& dir, const Mapper& mapper) { saveMap(toMap(mapper), dir); }

}  // namespace lio_sam_offline
