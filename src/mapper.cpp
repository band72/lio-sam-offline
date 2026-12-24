#include "lio_sam_offline/mapper.hpp"

#include <stdexcept>

#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/imu.hpp"

namespace lio_sam_offline {

Mapper::Mapper(const Config& config) : config_(config), projection_(config), preintegration_(config), map_(config) {}

void Mapper::addImu(const ImuSample& raw) {
  const ImuSample sample = toLidarFrame(raw, config_);
  projection_.addImu(sample);
  preintegration_.addImu(sample);
  lastImuNs_ = sample.stampNs;
  processReady();
}

void Mapper::addScan(LidarScan scan) {
  if (scan.points.empty()) {
    ++skipped_;
    return;
  }
  waiting_.push_back(std::move(scan));
  processReady();
}

void Mapper::finish() {
  processReady();
  skipped_ += waiting_.size();
  waiting_.clear();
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
  const auto projected = projection_.project(scan);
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
  preintegration_.correct(scan.stampNs, result->incremental, result->degenerate);
  ++mapped_;
}

void mapBag(const std::string& bag, const Config& config, Mapper& mapper,
            const std::function<bool(const RunProgress&)>& onProgress) {
  struct Stop {};
  RunProgress progress{0, countMessages(bag, config.pointCloudTopic), mapper};
  BagHandlers handlers;
  handlers.lidarTopic = config.pointCloudTopic;
  handlers.imuTopic = config.imuTopic;
  handlers.onImu = [&](const ImuSample& sample) { mapper.addImu(sample); };
  handlers.onLidar = [&](const LidarScan& scan) {
    mapper.addScan(scan);
    ++progress.scansRead;
    if (onProgress && !onProgress(progress)) throw Stop{};
  };
  try {
    readBag(bag, handlers);
  } catch (const Stop&) {
  }
  mapper.finish();
}

void saveMapFolder(const std::string& dir, const Mapper& mapper) {
  Map map;
  map.cloud.reset(new MapCloud(mapper.globalMap()));
  for (const auto& k : mapper.keyframes()) {
    map.trajectory.push_back({toSeconds(k.stampNs), {k.pose.x, k.pose.y, k.pose.z}, {k.pose.roll, k.pose.pitch, k.pose.yaw}});
    map.sizes.push_back({std::uint32_t(k.corners->size()), std::uint32_t(k.surfaces->size())});
  }
  saveMap(map, dir);
}

}  // namespace lio_sam_offline
