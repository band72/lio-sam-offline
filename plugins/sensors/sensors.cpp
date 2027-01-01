#include "sensors.hpp"

#include "my_sensors.hpp"

#include <algorithm>
#include <stdexcept>

namespace lio_sam_offline {

const std::vector<const Sensor*>& allSensors() {
  static const std::vector<const Sensor*> all = {&velodyne(), &ouster(), &livox()};
  return all;
}

bool isLidarType(const std::string& type) {
  if (type == "sensor_msgs/msg/PointCloud2") return true;
  return std::any_of(allSensors().begin(), allSensors().end(), [&](const Sensor* s) {
    return std::find(s->messageTypes.begin(), s->messageTypes.end(), type) != s->messageTypes.end();
  });
}

LidarScan decodeLidar(const std::string& type, const std::byte* data, std::size_t size, Encoding encoding) {
  for (const auto* s : allSensors())
    if (std::find(s->messageTypes.begin(), s->messageTypes.end(), type) != s->messageTypes.end())
      return s->decode(data, size, encoding);
  return decodePointCloud2(data, size, encoding);
}

void checkSensor(const LidarScan& scan, const Config& config) {
  // Velodyne and Ouster scans are laid out alike once read, so either setting works for both.
  const bool isLivox = scan.sensor == SensorType::Livox;
  if (isLivox == (config.sensor == SensorType::Livox)) return;
  throw std::runtime_error(isLivox ? "this recording is from a Livox: set sensor to 'livox', or choose a Livox model"
                                   : "this recording is not from a Livox: set sensor to the make that recorded it");
}

Config presetConfig(const std::string& name) {
  std::string names;
  for (const auto& p : presetsWithMine()) {
    if (p.name == name) return parseConfig(p.yaml, p.name);
    names += "\n  " + p.name;
  }
  if (name.rfind("riegl", 0) == 0) throw std::runtime_error(kRieglUnsupported);
  throw std::runtime_error("unknown sensor '" + name + "'. Known sensors:" + names);
}

}  // namespace lio_sam_offline
