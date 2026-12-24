#include "lio_sam_offline/mapper.hpp"

#include <pcl/io/pcd_io.h>
#include <unistd.h>

#include <cstring>
#include <filesystem>
#include <stdexcept>

#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/imu.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;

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

void checkOutputFolder(const std::string& dir) {
  if (dir.empty()) throw std::runtime_error("no output folder given");
  fs::path existing = fs::absolute(dir);
  if (fs::exists(existing)) {
    if (!fs::is_directory(existing)) throw std::runtime_error(dir + ": is a file, not a folder");
    if (!fs::is_empty(existing)) throw std::runtime_error(dir + ": already contains files; choose a new or empty folder");
  }
  while (!fs::exists(existing)) existing = existing.parent_path();
  if (!fs::is_directory(existing) || access(existing.c_str(), W_OK | X_OK) != 0)
    throw std::runtime_error(dir + ": cannot write in " + existing.string());
}

namespace {

// Same fields as LIO-SAM's transformations.pcd.
void saveTrajectory(const std::vector<Keyframe>& keyframes, const std::string& path) {
  pcl::PCLPointCloud2 out;
  const char* names[] = {"x", "y", "z", "intensity", "roll", "pitch", "yaw", "time"};
  for (int i = 0; i < 8; ++i) {
    pcl::PCLPointField f;
    f.name = names[i];
    f.offset = 4 * i;
    f.datatype = i < 7 ? pcl::PCLPointField::FLOAT32 : pcl::PCLPointField::FLOAT64;
    f.count = 1;
    out.fields.push_back(f);
  }
  out.height = 1;
  out.width = static_cast<std::uint32_t>(keyframes.size());
  out.point_step = 7 * sizeof(float) + sizeof(double);
  out.row_step = out.point_step * out.width;
  out.is_dense = true;
  out.data.resize(out.row_step);
  for (std::size_t i = 0; i < keyframes.size(); ++i) {
    const Pose& p = keyframes[i].pose;
    const float values[] = {p.x, p.y, p.z, float(i), p.roll, p.pitch, p.yaw};
    const double time = toSeconds(keyframes[i].stampNs);
    auto* at = out.data.data() + i * out.point_step;
    std::memcpy(at, values, sizeof values);
    std::memcpy(at + sizeof values, &time, sizeof time);
  }
  if (pcl::PCDWriter().writeBinary(path, out) < 0) throw std::runtime_error(path + ": could not be written");
}

}  // namespace

void saveMapFolder(const std::string& dir, const Mapper& mapper) {
  const MapCloud map = mapper.globalMap();
  if (map.empty()) throw std::runtime_error("no scans could be mapped, so there is no map to save");
  checkOutputFolder(dir);
  fs::create_directories(dir);
  // The map goes last: a folder with GlobalMap.pcd is complete.
  saveTrajectory(mapper.keyframes(), (fs::path(dir) / "transformations.pcd").string());
  exportCloud(map, (fs::path(dir) / "GlobalMap.pcd").string());
}

}  // namespace lio_sam_offline
