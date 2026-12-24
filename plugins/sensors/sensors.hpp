#pragma once
// What differs between makes of lidar. Each has a folder here with its reader and its settings, one .yaml per
// model. The settings are compiled in, so they are always there.
#include <cstdint>
#include <string>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

struct Sensor {
  SensorType type;
  const char* name;  // as in the settings file and the folder

  // How its driver fills a sensor_msgs/PointCloud2. A cloud with both of these fields is taken to be this sensor's.
  const char* ringField;
  const char* timeField;
  double secondsPerUnit;  // of the time field
  bool absoluteTime;      // counted from the clock's zero, not from the start of the scan
  const char* tagField;   // may be null
  bool (*keep)(std::uint8_t tag);

  // Message types of its own, besides PointCloud2.
  std::vector<std::string> messageTypes;
  LidarScan (*decode)(const std::byte* data, std::size_t size, Encoding encoding);
};

const Sensor& velodyne();
const Sensor& ouster();
const Sensor& livox();
const std::vector<const Sensor*>& allSensors();

// Reads a lidar message of any known type. Throws std::runtime_error if it cannot.
bool isLidarType(const std::string& messageType);
LidarScan decodeLidar(const std::string& messageType, const std::byte* data, std::size_t size,
                      Encoding encoding = Encoding::Ros2);

// Throws std::runtime_error if the scan cannot be from the sensor in the settings.
void checkSensor(const LidarScan& scan, const Config& config);

struct Preset {
  std::string name;   // folder and file, such as "livox/mid360"
  std::string label;  // from the file's first line
  std::string yaml;
};
const std::vector<Preset>& sensorPresets();
// Throws std::runtime_error listing the names there are if this is not one of them.
Config presetConfig(const std::string& name);

}  // namespace lio_sam_offline
