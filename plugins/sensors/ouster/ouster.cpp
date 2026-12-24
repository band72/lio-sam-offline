#include "../sensors.hpp"

namespace lio_sam_offline {

// ouster-ros: `t` is uint32 nanoseconds from the start of the scan.
const Sensor& ouster() {
  static const Sensor s{SensorType::Ouster, "ouster", "ring", "t", 1e-9, false, nullptr, nullptr, {}, nullptr};
  return s;
}

}  // namespace lio_sam_offline
