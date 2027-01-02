// See report_config.hpp.
#include "report_config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace lio_sam_offline {

namespace fs = std::filesystem;

namespace {

// Up to 6 significant digits, so that 9e-4 read back as 0.000899999985 is 0.0009 again.
std::string number(double value) {
  char text[32];
  std::snprintf(text, sizeof text, "%.6g", value == 0 ? 0.0 : value);
  return text;
}

std::string yesNo(bool value) { return value ? "yes" : "no"; }

template <typename M>
std::string numbers(const M& m, bool rows) {
  std::string out = "[";
  for (int row = 0; row < m.rows(); ++row)
    for (int col = 0; col < m.cols(); ++col)
      out += (row == 0 && col == 0 ? "" : rows && col == 0 ? "; " : " ") + number(m(row, col));
  return out + "]";
}

// Roll about x, then pitch about y, then yaw about z, in whole degrees; 180 rather than -180.
std::string angles(const Eigen::Matrix3d& r) {
  const auto degrees = [](double radians) {
    double d = std::round(radians * 180 / M_PI * 10) / 10 + 0.0;  // never "-0"
    if (d == -180) d = 180;
    return number(d) + "°";
  };
  const double pitch = std::asin(std::max(-1.0, std::min(1.0, -r(2, 0))));
  return "roll " + degrees(std::atan2(r(2, 1), r(2, 2))) + ", pitch " + degrees(pitch) + ", yaw " +
         degrees(std::atan2(r(1, 0), r(0, 0)));
}

std::string rotation(const Eigen::Matrix3d& r) { return numbers(r, true) + ", " + angles(r); }

std::string sensorName(SensorType type) {
  return type == SensorType::Velodyne ? "velodyne" : type == SensorType::Ouster ? "ouster" : "livox";
}

// A | in a value would end its cell.
std::string cell(std::string text) {
  for (std::size_t at = 0; (at = text.find('|', at)) != std::string::npos; at += 2) text.replace(at, 1, "\\|");
  return text;
}

class Report {
 public:
  void section(const std::string& title, const std::string& about = "") {
    out_ << "\n## " << title << "\n\n";
    if (!about.empty()) out_ << about << "\n\n";
  }
  void table() { out_ << "| Setting | Value | Unit | What it does | |\n|---|---|---|---|---|\n"; }
  void row(const char* name, const std::string& value, const std::string& byDefault, const char* unit, const char* what) {
    out_ << "| `" << name << "` | " << cell(value.empty() ? "(empty)" : value) << " | " << unit << " | " << what << " | "
         << (value == byDefault ? "" : "changed") << " |\n";
  }
  std::ostringstream out_;
};

}  // namespace

// The SLAM log keeps the line with every comma and quote turned into ;, so a setting starts only where a name and ": "
// follow "; ", and a value in [ ] or between ; ; is put back as it was.
Config configFromSettingsLine(const std::string& line) {
  if (line.find_first_not_of(" ;") == std::string::npos) throw std::runtime_error("the settings line is empty");
  const auto startsSetting = [&](std::size_t at) {
    std::size_t end = at;
    while (end < line.size() && (std::isalnum(static_cast<unsigned char>(line[end])) || line[end] == '_')) ++end;
    return end > at && line.compare(end, 2, ": ") == 0;
  };
  std::string yaml = "/**:\n  ros__parameters:\n";
  for (std::size_t from = 0; from < line.size();) {
    std::size_t to = from;
    while ((to = line.find("; ", to)) != std::string::npos && !startsSetting(to + 2)) ++to;
    if (to == std::string::npos) to = line.size();
    std::string setting = line.substr(from, to - from);
    const auto colon = setting.find(": ");
    if (colon != std::string::npos) {
      std::string value = setting.substr(colon + 2);
      if (value.size() >= 2 && value.front() == '[' && value.back() == ']')
        std::replace(value.begin(), value.end(), ';', ',');
      else if (value.size() >= 2 && value.front() == ';' && value.back() == ';')
        value = "\"" + value.substr(1, value.size() - 2) + "\"";
      setting = setting.substr(0, colon + 2) + value;
    }
    yaml += "    " + setting + "\n";
    from = to + 2;
  }
  return parseConfig(yaml, "the settings line");
}

std::string runConfigText(const Config& c, const SlamLog* run) {
  const Config d;  // LIO-SAM's defaults
  Report r;
  r.out_ << "# Run settings\n\n";
  if (run) {
    if (!run->recording.empty()) r.out_ << "- Recording: " << run->recording << "\n";
    if (!run->made.empty()) r.out_ << "- Made: " << run->made << "\n";
    if (!run->version.empty()) r.out_ << "- Program: lio-sam-offline " << run->version << "\n";
    r.out_ << "\n";
  }
  r.out_ << "Every setting the SLAM run uses, by sensor. *changed* marks a value that is not LIO-SAM's default.\n";

#define V(name, text) #name, text(c.name), text(d.name)
  r.section("Lidar");
  r.table();
  r.row("pointCloudTopic", c.pointCloudTopic, d.pointCloudTopic, "", "Topic of the point clouds");
  r.row("sensor", sensorName(c.sensor), sensorName(d.sensor), "", "Make of the lidar, which decides how points are read");
  r.row(V(N_SCAN, number), "rings", "Number of rings (rows) of the lidar");
  r.row(V(Horizon_SCAN, number), "columns", "Points per ring in one turn");
  r.row(V(downsampleRate, number), "", "Keep every n-th ring");
  r.row(V(lidarMinRange, number), "m", "Nearer points are dropped");
  r.row(V(lidarMaxRange, number), "m", "Farther points are dropped");
  const auto box = [](const Eigen::Matrix<double, 6, 1>& b) { return b.isZero() ? "none" : numbers(b.transpose(), false); };
  r.row(V(selfBox, box), "m", "Points in this box (x, y and z from and to, in the lidar's frame) are the vehicle, dropped");

  r.section("IMU");
  r.table();
  r.row("imuTopic", c.imuTopic, d.imuTopic, "", "Topic of the IMU readings");
  r.row(V(imuAccNoise, number), "m/s²", "Accelerometer noise");
  r.row(V(imuGyrNoise, number), "rad/s", "Gyroscope noise");
  r.row(V(imuAccBiasN, number), "m/s²", "How fast the accelerometer bias wanders");
  r.row(V(imuGyrBiasN, number), "rad/s", "How fast the gyroscope bias wanders");
  r.row(V(imuGravity, number), "m/s²", "Gravity where the recording was made");
  r.row(V(imuRPYWeight, number), "", "How much the IMU's own orientation counts, 0 to 1");
  r.row(V(extrinsicRot, rotation), "", "Turns the IMU's accelerations and turn rates into the lidar's frame");
  r.row(V(extrinsicRPY, rotation), "", "Turns the IMU's orientation into the lidar's frame");
  const auto vector = [](const Eigen::Vector3d& v) { return numbers(v.transpose(), false); };
  r.row(V(extrinsicTrans, vector), "m", "Where the IMU is from the lidar: x, y, z");
  r.row(V(useImuHeadingInitialization, yesNo), "", "Start the map facing the IMU's heading");
  r.row(V(imuHasOrientation, yesNo), "", "The IMU measures its own orientation");
  r.row(V(imuAccelerationInG, yesNo), "", "The IMU reads acceleration in g, not m/s²");

  r.section("GPS", c.gpsFactors ? "" : "Not used: `gpsFactors` is off, so the path is made from the lidar and IMU alone.");
  r.table();
  r.row(V(gpsFactors, yesNo), "", "Use GPS fixes inside SLAM");
  if (c.gpsFactors) {
    r.row("gpsFixTopic", c.gpsFixTopic.empty() ? "any" : c.gpsFixTopic, "any", "", "Topic of the GPS fixes");
    r.row(V(useGpsElevation, yesNo), "", "Use the GPS height too, not only x and y");
    r.row(V(gpsCovThreshold, number), "m²", "Fixes less certain than this are not used");
    r.row(V(gpsSampleDistance, number), "m", "Distance between the fixes used");
    r.row(V(gpsAntenna, vector), "m", "Where the antenna is from the lidar: x, y, z");
  }

  r.section("Features and mapping");
  r.table();
  r.row(V(edgeThreshold, number), "", "Curvature above which a point is an edge");
  r.row(V(surfThreshold, number), "", "Curvature below which a point is a surface");
  r.row(V(edgeFeatureMinValidNum, number), "points", "Fewest edge points for a scan to be matched");
  r.row(V(surfFeatureMinValidNum, number), "points", "Fewest surface points for a scan to be matched");
  r.row(V(odometrySurfLeafSize, number), "m", "Voxel size that thins surface points of each scan");
  r.row(V(mappingCornerLeafSize, number), "m", "Voxel size that thins edge points of the map");
  r.row(V(mappingSurfLeafSize, number), "m", "Voxel size that thins surface points of the map");
  r.row(V(z_tollerance, number), "m", "Most the height may change between scans");
  r.row(V(rotation_tollerance, number), "rad", "Most roll and pitch may change between scans");
  r.row(V(numberOfCores, number), "", "Cores used for matching");
  r.row(V(mappingProcessInterval, number), "s", "Least time between scans that are mapped");
  r.row(V(surroundingkeyframeAddingDistThreshold, number), "m", "Distance moved for a new keyframe");
  r.row(V(surroundingkeyframeAddingAngleThreshold, number), "rad", "Turn for a new keyframe");
  r.row(V(surroundingKeyframeDensity, number), "m", "Spacing of nearby keyframes matched against");
  r.row(V(surroundingKeyframeSearchRadius, number), "m", "How far nearby keyframes are looked for");

  r.section("Loop closure");
  r.table();
  r.row(V(loopClosureEnableFlag, yesNo), "", "Look for places driven through before");
  r.row(V(loopClosureForce, yesNo), "", "Join the end of the recording to its start");
  r.row(V(loopClosureFrequency, number), "Hz", "How often loops are looked for");
  r.row(V(surroundingKeyframeSize, number), "keyframes", "Keyframes kept around the vehicle");
  r.row(V(historyKeyframeSearchRadius, number), "m", "How near an earlier keyframe must be to close a loop");
  r.row(V(historyKeyframeSearchTimeDiff, number), "s", "How long ago it must have been");
  r.row(V(historyKeyframeSearchNum, number), "keyframes", "Keyframes around it that are matched");
  r.row(V(historyKeyframeFitnessScore, number), "m²", "Worst match that still closes a loop");
  r.row(V(misclosureDistribute, yesNo), "", "Spread the last misclosure over the path");
  r.row(V(misclosure, vector), "m", "The misclosure measured by the last run: x, y, z");

  r.section("Output");
  r.table();
  r.row("units", textOf(c.units), textOf(d.units), "", "Units of what comes out; settings are always in meters");
#undef V
  return r.out_.str();
}

std::string runConfigOfMap(const Map& map) {
  if (!map.slam || map.slam->settings.empty()) return {};
  return runConfigText(configFromSettingsLine(map.slam->settings), &*map.slam);
}

void writeRunConfig(const Map& map, const std::string& folder) {
  const std::string text = runConfigOfMap(map);
  if (text.empty()) return;
  std::error_code ignored;
  fs::create_directories(folder, ignored);
  const fs::path file = fs::path(folder) / "RUN-Config.md", partial = fs::path(folder) / "RUN-Config.md.part";
  try {
    {
      std::ofstream out(partial, std::ios::binary);
      out << text;
      if (!out) throw std::runtime_error(partial.string() + ": cannot be written");
    }
    fs::rename(partial, file);
  } catch (...) {
    fs::remove(partial, ignored);
    throw;
  }
}

}  // namespace lio_sam_offline
