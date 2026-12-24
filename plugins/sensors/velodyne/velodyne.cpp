#include "../sensors.hpp"

namespace lio_sam_offline {

// velodyne_driver: `time` is float seconds from the start of the scan.
const Sensor& velodyne() {
  static const Sensor s{SensorType::Velodyne, "velodyne", "ring", "time", 1, false, nullptr, nullptr, {}, nullptr};
  return s;
}

}  // namespace lio_sam_offline
