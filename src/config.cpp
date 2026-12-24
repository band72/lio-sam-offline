#include "lio_sam_offline/config.hpp"

#include <yaml-cpp/yaml.h>

#include <set>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

// Valid upstream settings that only matter to ROS, the viewer, or features not ported yet.
// clang-format off
const std::set<std::string> kUnused = {
    "use_sim_time", "odomTopic", "gpsTopic", "lidarFrame", "baselinkFrame", "odometryFrame", "mapFrame",
    "useGpsElevation", "gpsCovThreshold", "poseCovThreshold", "gpsSampleDistance", "landmarkVariance",
    "savePCD", "savePCDDirectory", "globalMapVisualizationSearchRadius", "globalMapVisualizationPoseDensity",
    "globalMapVisualizationLeafSize"};
// clang-format on

class Params {
 public:
  Params(const std::string& path, YAML::Node node) : path_(path), node_(std::move(node)) {}

  [[noreturn]] void fail(const std::string& key, const std::string& why) const {
    throw std::runtime_error(path_ + ": " + key + ": " + why);
  }

  template <class T>
  bool read(const std::string& key, T& out) {
    known_.insert(key);
    const YAML::Node v = node_[key];
    if (!v) return false;
    try {
      out = v.as<T>();
    } catch (const YAML::Exception&) {
      fail(key, "invalid value");
    }
    return true;
  }

  template <int Rows, int Cols>
  void read(const std::string& key, Eigen::Matrix<double, Rows, Cols>& out) {
    std::vector<double> v;
    if (!read(key, v)) return;
    if (v.size() != Rows * Cols) fail(key, "expected " + std::to_string(Rows * Cols) + " numbers");
    for (int i = 0; i < Rows * Cols; ++i) out(i / Cols, i % Cols) = v[i];
  }

  std::vector<std::string> unknown() const {
    std::vector<std::string> keys;
    for (const auto& entry : node_) {
      const auto key = entry.first.as<std::string>();
      if (!known_.count(key) && !kUnused.count(key)) keys.push_back(key);
    }
    return keys;
  }

 private:
  std::string path_;
  const YAML::Node node_;
  std::set<std::string> known_;
};

}  // namespace

Config loadConfig(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  if (!root.IsMap() || !root["/**"].IsMap() || !root["/**"]["ros__parameters"].IsMap())
    throw std::runtime_error(path + ": expected settings under '/**: ros__parameters:'");

  Params p(path, root["/**"]["ros__parameters"]);
  Config c;

  std::string sensor;
  if (!p.read("sensor", sensor)) p.fail("sensor", "missing; set it to 'velodyne' or 'ouster'");
  if (sensor == "velodyne")
    c.sensor = SensorType::Velodyne;
  else if (sensor == "ouster")
    c.sensor = SensorType::Ouster;
  else
    p.fail("sensor", "'" + sensor + "' is not 'velodyne' or 'ouster'");

    // clang-format off
#define READ(name) p.read(#name, c.name)
  READ(pointCloudTopic); READ(imuTopic);
  READ(N_SCAN); READ(Horizon_SCAN); READ(downsampleRate); READ(lidarMinRange); READ(lidarMaxRange);
  READ(imuAccNoise); READ(imuGyrNoise); READ(imuAccBiasN); READ(imuGyrBiasN); READ(imuGravity); READ(imuRPYWeight);
  READ(extrinsicRot); READ(extrinsicRPY); READ(extrinsicTrans); READ(useImuHeadingInitialization);
  READ(edgeThreshold); READ(surfThreshold); READ(edgeFeatureMinValidNum); READ(surfFeatureMinValidNum);
  READ(odometrySurfLeafSize); READ(mappingCornerLeafSize); READ(mappingSurfLeafSize);
  READ(z_tollerance); READ(rotation_tollerance); READ(numberOfCores); READ(mappingProcessInterval);
  READ(surroundingkeyframeAddingDistThreshold); READ(surroundingkeyframeAddingAngleThreshold);
  READ(surroundingKeyframeDensity); READ(surroundingKeyframeSearchRadius);
  READ(loopClosureEnableFlag); READ(loopClosureFrequency); READ(surroundingKeyframeSize);
  READ(historyKeyframeSearchRadius); READ(historyKeyframeSearchTimeDiff); READ(historyKeyframeSearchNum);
  READ(historyKeyframeFitnessScore);
#undef READ
  // clang-format on

  c.unknownKeys = p.unknown();
  return c;
}

}  // namespace lio_sam_offline
