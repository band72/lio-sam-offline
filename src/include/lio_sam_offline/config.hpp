#pragma once
#include <Eigen/Geometry>
#include <string>
#include <vector>

#include "lio_sam_offline/messages.hpp"
#include "lio_sam_offline/units.hpp"

namespace lio_sam_offline {

// Settings from a LIO-SAM-V2 params*.yaml file. Names and defaults match upstream.
struct Config {
  std::string pointCloudTopic = "points", imuTopic = "imu/data";
  SensorType sensor = SensorType::Ouster;
  Units units = Units::System;  // not in LIO-SAM-V2: of what comes out. The settings here are always in metres
  int N_SCAN = 64, Horizon_SCAN = 512, downsampleRate = 1;
  float lidarMinRange = 5.5f, lidarMaxRange = 1000.0f;

  float imuAccNoise = 9e-4f, imuGyrNoise = 1.6e-4f, imuAccBiasN = 5e-4f, imuGyrBiasN = 7e-5f;
  float imuGravity = 9.80511f, imuRPYWeight = 0.01f;
  Eigen::Matrix3d extrinsicRot = Eigen::Matrix3d::Identity(), extrinsicRPY = Eigen::Matrix3d::Identity();
  Eigen::Vector3d extrinsicTrans = Eigen::Vector3d::Zero();
  bool useImuHeadingInitialization = false;
  // Not in LIO-SAM-V2. Many built-in IMUs measure no orientation, and Livox ones report g instead of m/s².
  bool imuHasOrientation = true, imuAccelerationInG = false;

  float edgeThreshold = 1.0f, surfThreshold = 0.1f;
  int edgeFeatureMinValidNum = 10, surfFeatureMinValidNum = 100;
  float odometrySurfLeafSize = 0.4f, mappingCornerLeafSize = 0.2f, mappingSurfLeafSize = 0.4f;
  float z_tollerance = 1000.0f, rotation_tollerance = 1000.0f;
  int numberOfCores = 4;
  double mappingProcessInterval = 0.15;

  float surroundingkeyframeAddingDistThreshold = 1.0f, surroundingkeyframeAddingAngleThreshold = 0.2f;
  float surroundingKeyframeDensity = 2.0f, surroundingKeyframeSearchRadius = 50.0f;
  bool loopClosureEnableFlag = true;
  bool loopClosureForce = false;  // not in LIO-SAM-V2: the recording ends where it started, so join the two
  // Not in LIO-SAM-V2. `misclosure`: the end of the path as mapped minus where it should be, in metres, as the last run
  // measured it. If misclosureDistribute, the next run takes it out in proportion to the distance travelled.
  bool misclosureDistribute = false;
  Eigen::Vector3d misclosure = Eigen::Vector3d::Zero();
  float loopClosureFrequency = 1.0f;
  int surroundingKeyframeSize = 50;
  float historyKeyframeSearchRadius = 15.0f, historyKeyframeSearchTimeDiff = 30.0f;
  int historyKeyframeSearchNum = 25;
  float historyKeyframeFitnessScore = 0.3f;

  // GPS inside SLAM, in plugins/gps-slam. gpsFactors and gpsFixTopic and gpsAntenna are not in LIO-SAM-V2.
  bool gpsFactors = false, useGpsElevation = false;
  std::string gpsFixTopic;  // NavSatFix; empty: any
  float gpsCovThreshold = 2.0f, gpsSampleDistance = 5.0f;
  Eigen::Vector3d gpsAntenna = Eigen::Vector3d::Zero();  // in the lidar's frame

  // Returns in this box, in the scanner's frame, are the recording vehicle and are dropped: xmin xmax ymin ymax zmin
  // zmax, metres. All 0: none. Not in LIO-SAM-V2.
  Eigen::Matrix<double, 6, 1> selfBox = Eigen::Matrix<double, 6, 1>::Zero();

  // Keys in the file that nothing recognises (probably typos).
  std::vector<std::string> unknownKeys;
};

// Throws std::runtime_error naming the file and key when a value is missing or invalid.
// `sensor` is required: guessing it silently produces a wrong map.
Config loadConfig(const std::string& path);

// The same from text; `name` is what errors call it.
Config parseConfig(const std::string& yaml, const std::string& name);

// RIEGL scanners are not supported; this says why.
extern const char* const kRieglUnsupported;

// Throws std::runtime_error naming the first setting whose value cannot work.
void checkConfig(const Config& config);

// Writes every setting this program uses, in the form loadConfig() reads. Replaces `path` only once complete.
void saveConfig(const Config& config, const std::string& path);
std::string settingsLine(const Config& config);  // the same on one line, for the audit trail

}  // namespace lio_sam_offline
