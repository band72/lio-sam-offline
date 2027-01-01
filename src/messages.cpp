#include "lio_sam_offline/messages.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#include "../plugins/sensors/sensors.hpp"
#include "cdr.hpp"

namespace lio_sam_offline {
namespace {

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

ImuSample decodeImu(const std::byte* data, std::size_t size, Encoding encoding) {
  Cdr in(data, size, encoding);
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

LidarScan decodePointCloud2(const std::byte* data, std::size_t size, Encoding encoding) {
  Cdr in(data, size, encoding);
  LidarScan scan;
  scan.stampNs = in.headerStamp();
  const auto height = in.get<std::uint32_t>(), width = in.get<std::uint32_t>();

  std::map<std::string, Field> fields;
  const auto nFields = in.get<std::uint32_t>();
  for (std::uint32_t i = 0; i < nFields; ++i) {
    const std::string name = in.string();
    Field f;
    f.offset = in.get<std::uint32_t>();
    f.type = in.get<std::uint8_t>();
    in.get<std::uint32_t>();  // count
    fields[name] = f;
  }
  const Sensor* sensor = nullptr;
  for (const auto* s : allSensors())
    if (!sensor && fields.count(s->ringField) && fields.count(s->timeField)) sensor = s;
  if (!sensor)
    throw std::runtime_error(fields.count("ring") || fields.count("line")
                                 ? "point cloud has no per-point 'time', 't' or 'timestamp' field"
                                 : "point cloud has no 'ring' or 'line' field");
  scan.sensor = sensor->type;
  std::size_t needed = 0;  // bytes of each point that the fields reach
  const auto field = [&](const char* name) {
    const auto f = fields.find(name);
    if (f == fields.end()) throw std::runtime_error(std::string("point cloud has no '") + name + "' field");
    if (!typeSize(f->second.type)) throw std::runtime_error(std::string("point cloud field '") + name + "' has an unknown type");
    needed = std::max(needed, f->second.offset + typeSize(f->second.type));
    return f->second;
  };
  const Field x = field("x"), y = field("y"), z = field("z"), intensity = field("intensity");
  const Field ring = field(sensor->ringField), time = field(sensor->timeField);
  const Field tag = sensor->tagField && fields.count(sensor->tagField) ? field(sensor->tagField) : Field{};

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
      const double number = ring.read(p);
      if (!(number >= 0 && number <= 65535)) continue;  // also refuses NaN
      out.ring = static_cast<std::uint16_t>(number);
      if (tag.type && !sensor->keep(static_cast<std::uint8_t>(tag.read(p)))) continue;
      const double when = time.read(p) - (sensor->absoluteTime ? double(scan.stampNs) : 0);
      const double seconds = when * sensor->secondsPerUnit;
      if (!(std::abs(seconds) < 1e6)) continue;  // no scan lasts so long
      out.time = static_cast<float>(seconds);
      scan.points.push_back(out);
    }
  }
  return scan;
}

GnssFix decodeNavSatFix(const std::byte* data, std::size_t size, Encoding encoding) {
  Cdr in(data, size, encoding);
  GnssFix fix;
  fix.stampNs = in.headerStamp();
  fix.status = in.get<std::int8_t>();
  in.get<std::uint16_t>();  // service
  fix.latitude = in.get<double>();
  fix.longitude = in.get<double>();
  fix.altitude = in.get<double>();
  try {
    double covariance[9];
    for (double& c : covariance) c = in.get<double>();
    fix.varianceEast = covariance[0], fix.varianceNorth = covariance[4], fix.varianceUp = covariance[8];
  } catch (const std::runtime_error&) {
    // Cut short after the place: nothing is stated about how good it is.
  }
  return fix;
}

}  // namespace lio_sam_offline
