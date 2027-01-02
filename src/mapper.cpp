#include "lio_sam_offline/mapper.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <stdexcept>

#include "../plugins/clean-map/clean.hpp"
#include "../plugins/gps-slam/gps_slam.hpp"
#include "../plugins/sensors/sensors.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/imu.hpp"
#include "platform.hpp"

namespace lio_sam_offline {

Mapper::Mapper(const Config& config)
    : config_(config), prepare_(config), projection_(config), preintegration_(config), map_(config) {
  log_.settings = settingsLine(config), log_.version = LIO_SAM_VERSION " (" LIO_SAM_REVISION ")";
  const std::time_t now = std::time(nullptr);
  char made[32] = "";
  if (std::tm utc{}; platform::utcTime(&now, &utc) && std::strftime(made, sizeof made, "%Y-%m-%d %H:%M UTC", &utc))
    log_.made = made;
}

void Mapper::noteScan(SlamEvent::Kind kind, std::int64_t stampNs, std::size_t number, std::string detail) {
  note(log_, {kind, stampNs, stampNs, number, 1, std::move(detail)});
}

void Mapper::addImu(const ImuSample& raw) {
  const ImuSample sample = prepare_(raw);
  projection_.addImu(sample);
  preintegration_.addImu(sample);
  lastImuNs_ = sample.stampNs;
  processReady();
}

void Mapper::addScan(LidarScan scan) {
  checkSensor(scan, config_);
  ++read_;
  if (config_.selfBox[0] < config_.selfBox[1])
    scan.points.erase(std::remove_if(scan.points.begin(), scan.points.end(),
                                     [&](const auto& p) { return inBox(config_.selfBox, p.x, p.y, p.z); }),
                      scan.points.end());
  if (scan.points.empty()) {
    noteScan(SlamEvent::ScanSkipped, scan.stampNs, read_, "the scan has no points");
    ++skipped_;
    return;
  }
  waiting_.emplace_back(read_, std::move(scan));
  processReady();
}

void Mapper::finish(bool complete) {
  processReady();
  if (complete)
    for (const auto& [number, scan] : waiting_)
      noteScan(SlamEvent::ScanSkipped, scan.stampNs, number, "the IMU data ends before the scan does");
  skipped_ += waiting_.size();
  waiting_.clear();
  if (!complete || map_.keyframes().empty()) return;
  if (config_.gpsFactors) holdToGps();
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

void Mapper::holdToGps() {
  constexpr double kFar = 3;  // sigmas
  const auto& keyframes = map_.keyframes();
  const auto places = gpsPlaces(fixes_, keyframes, config_);
  if (places.empty()) {
    const auto stamp = keyframes.front().stampNs;
    note(log_, {SlamEvent::GpsUnused, stamp, stamp, 1, 1,
                std::to_string(fixes_.size()) + " fixes were read, too few of them good enough at the times of the path"});
    return;
  }
  const auto off = map_.holdToGps(places);
  for (std::size_t i = 0; i < off.size(); ++i) {
    if (!(off[i] > kFar)) continue;
    const auto stamp = keyframes[places[i].keyframe].stampNs;
    // Numbered by keyframe: fixes that disagree one after another are one stretch.
    note(log_, {SlamEvent::GpsDisagrees, stamp, stamp, i + 1, 1,
                "the path stays " + std::to_string(int(off[i])) + " times the GPS's own uncertainty from it (at the first fix)"});
  }
}

void Mapper::processReady() {
  // A scan can be corrected for motion once IMU data reaches its last point.
  while (!waiting_.empty() &&
         toSeconds(lastImuNs_) >= toSeconds(waiting_.front().second.stampNs) + waiting_.front().second.points.back().time) {
    process(waiting_.front().second, waiting_.front().first);
    waiting_.pop_front();
  }
}

void Mapper::process(const LidarScan& scan, std::size_t number) {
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
    // Scans left out by mappingProcessInterval are left out on purpose, and are not warnings.
    if (map_.keyframes().empty()) noteScan(SlamEvent::ScanSkipped, scan.stampNs, number, "no IMU data yet to start the map with");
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
  if (!result->matched)
    noteScan(SlamEvent::FewFeatures, scan.stampNs, number,
             std::to_string(result->corners) + " edge and " + std::to_string(result->surfaces) + " flat points; more than " +
                 std::to_string(config_.edgeFeatureMinValidNum) + " and " + std::to_string(config_.surfFeatureMinValidNum) +
                 " are needed");
  if (result->degenerate)
    noteScan(SlamEvent::WeakGeometry, scan.stampNs, number,
             std::to_string(result->weakDirections) + " of 6 directions not fixed by the surroundings (at the first scan)");
  preintegration_.correct(scan.stampNs, result->incremental, result->degenerate);
  if (const auto why = preintegration_.takeRestart(); !why.empty()) noteScan(SlamEvent::ImuRestart, scan.stampNs, number, why);
  ++mapped_;
}

void mapBag(const std::string& bag, const Config& config, Mapper& mapper,
            const std::function<bool(const RunProgress&)>& onProgress) {
  struct Stop {};
  RunProgress progress{0, countMessages(bag, config.pointCloudTopic), mapper, 0};
  BagHandlers handlers;
  mapper.setRecording(std::filesystem::path(bag).filename().string());
  handlers.lidarTopic = config.pointCloudTopic;
  handlers.imuTopic = config.imuTopic;
  handlers.onImu = [&](const ImuSample& sample) { mapper.addImu(sample); };
  if (config.gpsFactors) {
    handlers.gnssTopic = config.gpsFixTopic;
    handlers.onGnss = [&](const GnssFix& f) { mapper.addGnss(f); };
  }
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
  map.slam = mapper.slamLog();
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
