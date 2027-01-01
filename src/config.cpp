#include "lio_sam_offline/config.hpp"

#include <yaml-cpp/yaml.h>

#include <functional>
#include <set>
#include <sstream>
#include <stdexcept>

#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

// Valid upstream settings that only matter to ROS, the viewer, or features not ported yet.
// clang-format off
const std::set<std::string> kUnused = {
    "use_sim_time", "odomTopic", "gpsTopic", "lidarFrame", "baselinkFrame", "odometryFrame", "mapFrame",
    "poseCovThreshold", "landmarkVariance",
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

const char* const kRieglUnsupported =
    "RIEGL scanners are not supported: their files are proprietary, and their scans do not overlap the way this method needs. "
    "See plugins/sensors/riegl/README.md";

static Config readConfig(const std::string& path, const std::function<YAML::Node()>& open);

Config loadConfig(const std::string& path) {
  return readConfig(path, [&] { return YAML::LoadFile(path); });
}
Config parseConfig(const std::string& yaml, const std::string& name) {
  return readConfig(name, [&] { return YAML::Load(yaml); });
}

static Config readConfig(const std::string& path, const std::function<YAML::Node()>& open) {
  YAML::Node root;
  try {
    root = open();
  } catch (const YAML::Exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
  if (!root.IsMap() || !root["/**"].IsMap() || !root["/**"]["ros__parameters"].IsMap())
    throw std::runtime_error(path + ": expected settings under '/**: ros__parameters:'");

  Params p(path, root["/**"]["ros__parameters"]);
  Config c;

  std::string sensor;
  if (!p.read("sensor", sensor)) p.fail("sensor", "missing; set it to 'velodyne', 'ouster' or 'livox'");
  if (sensor == "velodyne")
    c.sensor = SensorType::Velodyne;
  else if (sensor == "ouster")
    c.sensor = SensorType::Ouster;
  else if (sensor == "livox")
    c.sensor = SensorType::Livox;
  else if (sensor == "riegl")
    p.fail("sensor", kRieglUnsupported);
  else
    p.fail("sensor", "'" + sensor + "' is not 'velodyne', 'ouster' or 'livox'");

  std::string units;
  if (p.read("units", units)) try {
      c.units = unitsFrom(units);
    } catch (const std::exception& e) {
      p.fail("units", e.what());
    }

    // clang-format off
#define READ(name) p.read(#name, c.name)
  READ(pointCloudTopic); READ(imuTopic);
  READ(N_SCAN); READ(Horizon_SCAN); READ(downsampleRate); READ(lidarMinRange); READ(lidarMaxRange);
  READ(imuAccNoise); READ(imuGyrNoise); READ(imuAccBiasN); READ(imuGyrBiasN); READ(imuGravity); READ(imuRPYWeight);
  READ(extrinsicRot); READ(extrinsicRPY); READ(extrinsicTrans); READ(useImuHeadingInitialization);
  READ(imuHasOrientation); READ(imuAccelerationInG);
  READ(edgeThreshold); READ(surfThreshold); READ(edgeFeatureMinValidNum); READ(surfFeatureMinValidNum);
  READ(odometrySurfLeafSize); READ(mappingCornerLeafSize); READ(mappingSurfLeafSize);
  READ(z_tollerance); READ(rotation_tollerance); READ(numberOfCores); READ(mappingProcessInterval);
  READ(surroundingkeyframeAddingDistThreshold); READ(surroundingkeyframeAddingAngleThreshold);
  READ(surroundingKeyframeDensity); READ(surroundingKeyframeSearchRadius);
  READ(misclosureDistribute); READ(misclosure);
  READ(loopClosureEnableFlag); READ(loopClosureForce); READ(loopClosureFrequency); READ(surroundingKeyframeSize);
  READ(historyKeyframeSearchRadius); READ(historyKeyframeSearchTimeDiff); READ(historyKeyframeSearchNum);
  READ(historyKeyframeFitnessScore);
  READ(selfBox); READ(gpsFactors); READ(gpsFixTopic); READ(useGpsElevation); READ(gpsCovThreshold); READ(gpsSampleDistance); READ(gpsAntenna);
#undef READ
  // clang-format on

  c.unknownKeys = p.unknown();
  return c;
}

Units unitsFrom(const std::string& text) {
  if (text == "metres") return Units::Meters;  // old spelling: in maps and settings saved earlier
  for (const auto u : {Units::System, Units::Meters, Units::UsSurveyFeet})
    if (text == textOf(u)) return u;
  throw std::runtime_error("'" + text + "' is not 'system', 'meters' or 'us-survey-feet'");
}
const char* textOf(Units units) {
  return units == Units::Meters ? "meters" : units == Units::UsSurveyFeet ? "us-survey-feet" : "system";
}

void checkConfig(const Config& c) {
  const auto need = [](bool ok, const char* key, const char* what) {
    if (!ok) throw std::runtime_error(std::string(key) + ": " + what);
  };
#define POSITIVE(name) need(c.name > 0, #name, "must be more than 0")
#define NOT_NEGATIVE(name) need(c.name >= 0, #name, "must not be negative")
  need(!c.pointCloudTopic.empty(), "pointCloudTopic", "must not be empty");
  need(!c.imuTopic.empty(), "imuTopic", "must not be empty");
  POSITIVE(N_SCAN);
  POSITIVE(Horizon_SCAN);
  POSITIVE(downsampleRate);
  NOT_NEGATIVE(lidarMinRange);
  need(c.lidarMaxRange > c.lidarMinRange, "lidarMaxRange", "must be more than lidarMinRange");
  POSITIVE(imuAccNoise);
  POSITIVE(imuGyrNoise);
  POSITIVE(imuAccBiasN);
  POSITIVE(imuGyrBiasN);
  POSITIVE(imuGravity);
  need(c.imuRPYWeight >= 0 && c.imuRPYWeight <= 1, "imuRPYWeight", "must be from 0 to 1");
  POSITIVE(edgeThreshold);
  POSITIVE(surfThreshold);
  NOT_NEGATIVE(edgeFeatureMinValidNum);
  NOT_NEGATIVE(surfFeatureMinValidNum);
  POSITIVE(odometrySurfLeafSize);
  POSITIVE(mappingCornerLeafSize);
  POSITIVE(mappingSurfLeafSize);
  NOT_NEGATIVE(z_tollerance);
  NOT_NEGATIVE(rotation_tollerance);
  POSITIVE(numberOfCores);
  NOT_NEGATIVE(mappingProcessInterval);
  POSITIVE(surroundingkeyframeAddingDistThreshold);
  POSITIVE(surroundingkeyframeAddingAngleThreshold);
  POSITIVE(surroundingKeyframeDensity);
  POSITIVE(surroundingKeyframeSearchRadius);
  POSITIVE(loopClosureFrequency);
  POSITIVE(surroundingKeyframeSize);
  POSITIVE(historyKeyframeSearchRadius);
  NOT_NEGATIVE(historyKeyframeSearchTimeDiff);
  NOT_NEGATIVE(historyKeyframeSearchNum);
  POSITIVE(historyKeyframeFitnessScore);
  NOT_NEGATIVE(gpsCovThreshold);
  NOT_NEGATIVE(gpsSampleDistance);
  need(c.selfBox.allFinite(), "selfBox", "must be six numbers");
  need(c.gpsAntenna.allFinite(), "gpsAntenna", "must be three numbers");
  need(c.misclosure.allFinite(), "misclosure", "must be three numbers");
  need(!c.misclosureDistribute || !c.misclosure.isZero(), "misclosure", "is 0, so there is nothing to spread; Run measures it");
  need(!c.misclosureDistribute || !c.loopClosureForce, "misclosureDistribute",
       "cannot be used together with loopClosureForce; turn one of them off");
#undef POSITIVE
#undef NOT_NEGATIVE
}

std::string configText(const Config& c) {
  YAML::Emitter out;
  out.SetFloatPrecision(9);
  out.SetDoublePrecision(17);
  out << YAML::BeginMap << YAML::Key << "/**" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "ros__parameters" << YAML::Value << YAML::BeginMap;
  const auto write = [&](const char* key, const auto& value) { out << YAML::Key << key << YAML::Value << value; };
  const auto matrix = [&](const char* key, const auto& m) {
    out << YAML::Key << key << YAML::Value << YAML::Flow << YAML::BeginSeq;
    for (int row = 0; row < m.rows(); ++row)
      for (int col = 0; col < m.cols(); ++col) out << double(m(row, col));
    out << YAML::EndSeq;
  };
  // clang-format off
#define WRITE(name) write(#name, c.name)
  WRITE(pointCloudTopic); WRITE(imuTopic);
  write("sensor", c.sensor == SensorType::Velodyne ? "velodyne" : c.sensor == SensorType::Ouster ? "ouster" : "livox");
  write("units", std::string(textOf(c.units)));
  WRITE(N_SCAN); WRITE(Horizon_SCAN); WRITE(downsampleRate); WRITE(lidarMinRange); WRITE(lidarMaxRange);
  WRITE(imuAccNoise); WRITE(imuGyrNoise); WRITE(imuAccBiasN); WRITE(imuGyrBiasN); WRITE(imuGravity); WRITE(imuRPYWeight);
  matrix("extrinsicRot", c.extrinsicRot); matrix("extrinsicRPY", c.extrinsicRPY); matrix("extrinsicTrans", c.extrinsicTrans);
  WRITE(useImuHeadingInitialization); WRITE(imuHasOrientation); WRITE(imuAccelerationInG);
  WRITE(edgeThreshold); WRITE(surfThreshold); WRITE(edgeFeatureMinValidNum); WRITE(surfFeatureMinValidNum);
  WRITE(odometrySurfLeafSize); WRITE(mappingCornerLeafSize); WRITE(mappingSurfLeafSize);
  WRITE(z_tollerance); WRITE(rotation_tollerance); WRITE(numberOfCores); WRITE(mappingProcessInterval);
  WRITE(surroundingkeyframeAddingDistThreshold); WRITE(surroundingkeyframeAddingAngleThreshold);
  WRITE(surroundingKeyframeDensity); WRITE(surroundingKeyframeSearchRadius);
  WRITE(misclosureDistribute); matrix("misclosure", c.misclosure);
  WRITE(loopClosureEnableFlag); WRITE(loopClosureForce); WRITE(loopClosureFrequency); WRITE(surroundingKeyframeSize);
  WRITE(historyKeyframeSearchRadius); WRITE(historyKeyframeSearchTimeDiff); WRITE(historyKeyframeSearchNum);
  WRITE(historyKeyframeFitnessScore);
  WRITE(gpsFactors); WRITE(gpsFixTopic); WRITE(useGpsElevation); WRITE(gpsCovThreshold); WRITE(gpsSampleDistance);
  matrix("gpsAntenna", c.gpsAntenna);
  matrix("selfBox", c.selfBox.transpose());
#undef WRITE
  // clang-format on
  out << YAML::EndMap << YAML::EndMap << YAML::EndMap;
  return std::string(out.c_str()) + "\n";
}

void saveConfig(const Config& c, const std::string& path) {
  checkConfig(c);
  writeFile(path, configText(c));
}

std::string settingsLine(const Config& c) {
  std::istringstream all(configText(c));
  std::string out;
  for (std::string line; std::getline(all, line);) {
    const auto from = line.find_first_not_of(' ');
    if (from == std::string::npos || line.back() == ':') continue;  // the headings
    out += (out.empty() ? "" : "; ") + line.substr(from);
  }
  return out;
}

}  // namespace lio_sam_offline
