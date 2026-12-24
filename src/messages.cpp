#include "lio_sam_offline/messages.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>

namespace lio_sam_offline {
namespace {

// Reads the little-endian CDR encoding used by ROS 2. Values align to their size, counted
// from the end of the 4-byte encapsulation header.
class Cdr {
 public:
  Cdr(const std::byte* data, std::size_t size) : data_(data), size_(size) {
    if (size < 4) throw std::runtime_error("message is truncated");
    if (data[1] != std::byte{1}) throw std::runtime_error("message is not little-endian CDR");
  }

  template <class T>
  T get() {
    pos_ = 4 + (pos_ - 4 + sizeof(T) - 1) / sizeof(T) * sizeof(T);
    T v;
    std::memcpy(&v, bytes(sizeof v), sizeof v);
    return v;
  }

  const std::byte* bytes(std::size_t n) {
    if (pos_ > size_ || n > size_ - pos_) throw std::runtime_error("message is truncated");
    const std::byte* p = data_ + pos_;
    pos_ += n;
    return p;
  }

  std::string string() {
    const auto n = get<std::uint32_t>();
    std::string s(reinterpret_cast<const char*>(bytes(n)), n);
    if (!s.empty()) s.pop_back();  // stored with its terminating NUL
    return s;
  }

  std::int64_t headerStamp() {
    const auto sec = get<std::int32_t>();
    const auto ns = get<std::uint32_t>();
    string();  // frame_id
    return std::int64_t{sec} * 1000000000 + ns;
  }

  Eigen::Vector3d vector3() {
    const double x = get<double>(), y = get<double>(), z = get<double>();
    return {x, y, z};
  }

  void skipCovariance() {
    for (int i = 0; i < 9; ++i) get<double>();
  }

 private:
  const std::byte* data_;
  std::size_t size_, pos_ = 4;
};

// sensor_msgs/PointField datatypes, INT8 = 1 .. FLOAT64 = 8.
std::size_t typeSize(std::uint8_t type) {
  static constexpr std::size_t kSizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
  return type < std::size(kSizes) ? kSizes[type] : 0;
}

struct Field {
  std::uint32_t offset = 0;
  std::uint8_t type = 0;  // 0: absent

  template <class T>
  static double as(const std::byte* p) {
    T v;
    std::memcpy(&v, p, sizeof v);
    return static_cast<double>(v);
  }

  double read(const std::byte* point) const {
    const std::byte* p = point + offset;
    switch (type) {
      case 1: return as<std::int8_t>(p);
      case 2: return as<std::uint8_t>(p);
      case 3: return as<std::int16_t>(p);
      case 4: return as<std::uint16_t>(p);
      case 5: return as<std::int32_t>(p);
      case 6: return as<std::uint32_t>(p);
      case 7: return as<float>(p);
      default: return as<double>(p);
    }
  }
};

}  // namespace

ImuSample decodeImu(const std::byte* data, std::size_t size) {
  Cdr in(data, size);
  ImuSample m;
  m.stampNs = in.headerStamp();
  const double x = in.get<double>(), y = in.get<double>(), z = in.get<double>(), w = in.get<double>();
  m.orientation = Eigen::Quaterniond(w, x, y, z);
  in.skipCovariance();
  m.angularVelocity = in.vector3();
  in.skipCovariance();
  m.linearAcceleration = in.vector3();
  return m;
}

LidarScan decodePointCloud2(const std::byte* data, std::size_t size) {
  Cdr in(data, size);
  LidarScan scan;
  scan.stampNs = in.headerStamp();
  const auto height = in.get<std::uint32_t>(), width = in.get<std::uint32_t>();

  Field x, y, z, intensity, ring, time, t;
  std::size_t needed = 0;  // bytes of each point that the fields reach
  const auto nFields = in.get<std::uint32_t>();
  for (std::uint32_t i = 0; i < nFields; ++i) {
    const std::string name = in.string();
    Field f;
    f.offset = in.get<std::uint32_t>();
    f.type = in.get<std::uint8_t>();
    in.get<std::uint32_t>();  // count
    Field* target = name == "x"           ? &x
                    : name == "y"         ? &y
                    : name == "z"         ? &z
                    : name == "intensity" ? &intensity
                    : name == "ring"      ? &ring
                    : name == "time"      ? &time
                    : name == "t"         ? &t
                                          : nullptr;
    if (!target) continue;
    if (!typeSize(f.type)) throw std::runtime_error("point cloud field '" + name + "' has an unknown type");
    needed = std::max(needed, f.offset + typeSize(f.type));
    *target = f;
  }
  for (const auto& [field, name] : {std::pair{&x, "x"}, {&y, "y"}, {&z, "z"}, {&intensity, "intensity"}, {&ring, "ring"}})
    if (!field->type) throw std::runtime_error(std::string("point cloud has no '") + name + "' field");
  if (!time.type && !t.type) throw std::runtime_error("point cloud has no per-point 'time' or 't' field");

  if (in.get<std::uint8_t>()) throw std::runtime_error("big-endian point clouds are not supported");
  const auto pointStep = in.get<std::uint32_t>();
  auto rowStep = in.get<std::uint32_t>();
  if (height == 1) rowStep = width * pointStep;  // some writers leave it 0 for single-row clouds
  const auto dataSize = in.get<std::uint32_t>();
  if (needed > pointStep || std::uint64_t{width} * pointStep > rowStep || std::uint64_t{height} * rowStep > dataSize)
    throw std::runtime_error("point cloud layout is inconsistent");
  const std::byte* points = in.bytes(dataSize);

  scan.points.reserve(std::size_t{height} * width);
  for (std::uint32_t row = 0; row < height; ++row) {
    for (std::uint32_t col = 0; col < width; ++col) {
      const std::byte* p = points + std::size_t{row} * rowStep + std::size_t{col} * pointStep;
      LidarPoint out;
      out.x = static_cast<float>(x.read(p));
      out.y = static_cast<float>(y.read(p));
      out.z = static_cast<float>(z.read(p));
      if (!std::isfinite(out.x) || !std::isfinite(out.y) || !std::isfinite(out.z)) continue;
      out.intensity = static_cast<float>(intensity.read(p));
      out.ring = static_cast<std::uint16_t>(ring.read(p));
      out.time = static_cast<float>(time.type ? time.read(p) : t.read(p) * 1e-9);
      scan.points.push_back(out);
    }
  }
  return scan;
}

GnssFix decodeNavSatFix(const std::byte* data, std::size_t size) {
  Cdr in(data, size);
  GnssFix fix;
  fix.stampNs = in.headerStamp();
  fix.status = in.get<std::int8_t>();
  in.get<std::uint16_t>();  // service
  fix.latitude = in.get<double>();
  fix.longitude = in.get<double>();
  fix.altitude = in.get<double>();
  return fix;
}

}  // namespace lio_sam_offline
