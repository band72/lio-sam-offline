#include <algorithm>
#include <cmath>

#include "../../../src/cdr.hpp"
#include "../sensors.hpp"

namespace lio_sam_offline {
namespace {

// Bits 4 and 5 say how likely a point is to be noise, such as rain or dust: 0 is a normal point and 1 slightly
// doubtful. FAST-LIO and others keep the same two.
bool keep(std::uint8_t tag) { return ((tag >> 4) & 3) <= 1; }

// livox_ros_driver2/msg/CustomMsg: Header, uint64 timebase, uint32 point_num, uint8 lidar_id, uint8[3] rsvd,
// CustomPoint[] {uint32 offset_time (ns), float32 x y z, uint8 reflectivity tag line}.
LidarScan decodeCustom(const std::byte* data, std::size_t size, Encoding encoding) {
  Cdr in(data, size, encoding);
  LidarScan scan;
  scan.sensor = SensorType::Livox;
  scan.stampNs = in.headerStamp();
  in.get<std::uint64_t>();  // timebase: the driver writes the same time in the header
  in.get<std::uint32_t>();  // point_num: the array has its own count
  in.bytes(4);
  const auto count = in.get<std::uint32_t>();
  scan.points.reserve(std::min<std::size_t>(count, size / 19));
  for (std::uint32_t i = 0; i < count; ++i) {
    LidarPoint p;
    p.time = float(in.get<std::uint32_t>() * 1e-9);
    p.x = in.get<float>(), p.y = in.get<float>(), p.z = in.get<float>();
    p.intensity = in.get<std::uint8_t>();
    const auto tag = in.get<std::uint8_t>();
    p.ring = in.get<std::uint8_t>();
    if (keep(tag) && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) scan.points.push_back(p);
  }
  return scan;
}

}  // namespace

// livox_ros_driver2. In its PointCloud2, `timestamp` is float64 nanoseconds on the same clock as the header.
const Sensor& livox() {
  static const Sensor s{SensorType::Livox,
                        "livox",
                        "line",
                        "timestamp",
                        1e-9,
                        true,
                        "tag",
                        keep,
                        {"livox_ros_driver2/msg/CustomMsg", "livox_ros_driver/msg/CustomMsg", "livox_interfaces/msg/CustomMsg"},
                        decodeCustom};
  return s;
}

}  // namespace lio_sam_offline
