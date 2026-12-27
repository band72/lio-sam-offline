#include "ouster_recording.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <mcap/writer.hpp>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

constexpr double kGravity = 9.80665, kRadians = M_PI / 180;
constexpr std::int64_t kSecond = 1000000000;
constexpr std::uint32_t kPointSize = 22;

template <class T>
T at(const std::byte* p, std::size_t offset) {
  T v;
  std::memcpy(&v, p + offset, sizeof v);
  return v;
}

// Little-endian CDR, as in ROS 2.
class Message {
 public:
  template <class T>
  Message& put(T v) {
    while ((bytes_.size() - 4) % sizeof(T)) bytes_.push_back(std::byte{0});
    return raw(&v, sizeof v);
  }
  Message& raw(const void* p, std::size_t n) {
    const auto* b = static_cast<const std::byte*>(p);
    bytes_.insert(bytes_.end(), b, b + n);
    return *this;
  }
  Message& text(const std::string& s) { return put(std::uint32_t(s.size() + 1)).raw(s.c_str(), s.size() + 1); }
  Message& header(std::int64_t ns, const char* frame) {
    return put(std::int32_t(ns / kSecond)).put(std::uint32_t(ns % kSecond)).text(frame);
  }
  Message& unknownCovariance(double first = 0) {
    put(first);
    for (int i = 1; i < 9; ++i) put(0.0);
    return *this;
  }
  const std::vector<std::byte>& bytes() const { return bytes_; }

 private:
  std::vector<std::byte> bytes_{std::byte{0}, std::byte{1}, std::byte{0}, std::byte{0}};
};

// For programs that do not know the messages already.
#define NEXT_TYPE "================================================================================\n"
#define HEADER_TYPES                                                                           \
  NEXT_TYPE "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n" NEXT_TYPE \
            "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n"
constexpr char kCloudType[] =
    "std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\nbool is_bigendian\n"
    "uint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense\n" HEADER_TYPES NEXT_TYPE
    "MSG: sensor_msgs/PointField\nuint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\nuint8 INT32=5\nuint8 UINT32=6\n"
    "uint8 FLOAT32=7\nuint8 FLOAT64=8\nstring name\nuint32 offset\nuint8 datatype\nuint32 count\n";
constexpr char kImuType[] =
    "std_msgs/Header header\ngeometry_msgs/Quaternion orientation\nfloat64[9] orientation_covariance\n"
    "geometry_msgs/Vector3 angular_velocity\nfloat64[9] angular_velocity_covariance\n"
    "geometry_msgs/Vector3 linear_acceleration\nfloat64[9] linear_acceleration_covariance\n" HEADER_TYPES NEXT_TYPE
    "MSG: geometry_msgs/Quaternion\nfloat64 x\nfloat64 y\nfloat64 z\nfloat64 w\n" NEXT_TYPE
    "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n";
#undef HEADER_TYPES
#undef NEXT_TYPE

}  // namespace

struct OusterRecording::File {
  explicit File(const std::string& path) {
    mcap::McapWriterOptions options("ros2");
    options.compressionLevel = mcap::CompressionLevel::Fast;  // it has to keep up with the sensor
    if (const auto s = writer.open(path, options); !s.ok()) throw std::runtime_error("cannot write " + path + ": " + s.message);
    points = channel("/ouster/points", "sensor_msgs/msg/PointCloud2", kCloudType);
    imu = channel("/ouster/imu", "sensor_msgs/msg/Imu", kImuType);
  }

  mcap::ChannelId channel(const char* topic, const char* type, const char* text) {
    mcap::Schema schema(type, "ros2msg", text);
    writer.addSchema(schema);
    mcap::Channel c(topic, "cdr", schema.id);
    writer.addChannel(c);
    return c.id;
  }

  void write(mcap::ChannelId to, std::int64_t time, const Message& message) {
    mcap::Message m;
    m.channelId = to;
    m.logTime = m.publishTime = mcap::Timestamp(time);
    m.data = message.bytes().data();
    m.dataSize = message.bytes().size();
    if (const auto s = writer.write(m); !s.ok()) throw std::runtime_error("cannot write the recording: " + s.message);
  }

  mcap::McapWriter writer;
  mcap::ChannelId points = 0, imu = 0;
};

OusterRecording::OusterRecording(const std::string& path, OusterFormat format)
    : format_(std::move(format)), file_(std::make_unique<File>(path)) {
  const auto rings = std::size_t(format_.rings());
  for (int m = 0; m < format_.columns; ++m) {
    turn_.push_back(2 * M_PI * (1 - double(m) / format_.columns));
    for (std::size_t r = 0; r < rings; ++r) {
      const double turn = turn_.back() - format_.side[r] * kRadians, level = std::cos(format_.up[r] * kRadians);
      x_.push_back(std::cos(turn) * level);
      y_.push_back(std::sin(turn) * level);
    }
  }
  for (const double up : format_.up) z_.push_back(std::sin(up * kRadians));
}

OusterRecording::~OusterRecording() {
  if (file_) file_->writer.close();
}

void OusterRecording::addLidar(const std::byte* packet, std::int64_t receivedNs) {
  const std::size_t size = format_.columnSize();
  const std::int64_t last = at<std::int64_t>(packet, std::size_t(format_.columnsPerPacket - 1) * size);
  if (!started_) shift_ = receivedNs - last, started_ = true;
  // Its clock went back, or jumped. Packets that overtake each other differ by much less.
  else if (std::abs(last - lastLidar_) > 3600 * kSecond || last < lastLidar_ - kSecond)
    throw std::runtime_error("the scanner's clock jumped; it may have restarted");
  lastLidar_ = last;
  for (int i = 0; i < format_.columnsPerPacket; ++i) {
    const std::byte* column = packet + std::size_t(i) * size;
    const int frame = at<std::uint16_t>(column, 10);
    if (frame != frame_) finishScan(), frame_ = frame;
    if (at<std::uint32_t>(column, size - 4) == 0xFFFFFFFF && at<std::uint16_t>(column, 8) < format_.columns)
      columns_.insert(columns_.end(), column, column + size);
  }
}

void OusterRecording::finishScan() {
  const std::size_t size = format_.columnSize(), columns = columns_.size() / size, rings = format_.up.size();
  std::vector<std::byte> scan;
  scan.swap(columns_);
  columns_.reserve(std::size_t(format_.columns) * size);
  if (columns == 0 || columns < std::size_t(format_.columnsUsed) / 2) return;

  std::int64_t start = at<std::int64_t>(scan.data(), 0);
  for (std::size_t c = 1; c < columns; ++c) start = std::min(start, at<std::int64_t>(scan.data(), c * size));
  std::vector<std::byte> points;
  points.reserve(columns * rings * kPointSize);
  std::uint32_t lasted = 0;
  for (std::size_t c = 0; c < columns; ++c) {
    const std::byte* column = scan.data() + c * size;
    const std::size_t m = at<std::uint16_t>(column, 8);
    const auto t = std::uint32_t(at<std::int64_t>(column, 0) - start);
    const double ox = format_.beamOrigin * std::cos(turn_[m]), oy = format_.beamOrigin * std::sin(turn_[m]);
    for (std::size_t r = 0; r < rings; ++r) {
      const std::byte* pixel = column + 16 + 12 * r;
      const std::uint32_t range = at<std::uint32_t>(pixel, 0) & 0xFFFFF;  // mm
      if (range == 0) continue;
      const double d = range * 1e-3 - format_.beamOrigin;
      const float xyzi[] = {float(d * x_[m * rings + r] + ox), float(d * y_[m * rings + r] + oy), float(d * z_[r]),
                            float(at<std::uint16_t>(pixel, 6))};
      const auto ring = std::uint16_t(r);
      const std::size_t to = points.size();
      points.resize(to + kPointSize);
      std::memcpy(&points[to], xyzi, 16);
      std::memcpy(&points[to + 16], &t, 4);
      std::memcpy(&points[to + 20], &ring, 2);
      lasted = std::max(lasted, t);
    }
  }

  Message cloud;
  const auto count = std::uint32_t(points.size() / kPointSize), bytes = std::uint32_t(points.size());
  cloud.header(start + shift_, "os_lidar").put(std::uint32_t(1)).put(count).put(std::uint32_t(6));
  const auto field = [&](const char* name, std::uint32_t offset, std::uint8_t type) {
    cloud.text(name).put(offset).put(type).put(std::uint32_t(1));
  };
  field("x", 0, 7), field("y", 4, 7), field("z", 8, 7), field("intensity", 12, 7), field("t", 16, 6), field("ring", 20, 4);
  cloud.put(std::uint8_t(0)).put(kPointSize).put(bytes).put(bytes).raw(points.data(), points.size()).put(std::uint8_t(1));
  // Logged when the scan ended, as a driver does.
  file_->write(file_->points, start + shift_ + lasted, cloud);
  if (counts_.scans++ == 0) firstScan_ = start;
  counts_.whole += columns >= std::size_t(format_.columnsUsed);
  counts_.seconds = double(start - firstScan_ + lasted) * 1e-9;
}

void OusterRecording::addImu(const std::byte* packet) {
  if (!started_) return;
  const auto time = at<std::int64_t>(packet, 16);  // of the gyroscope
  float v[6];                                      // g, then degrees per second
  std::memcpy(v, packet + 24, sizeof v);
  Message m;
  m.header(time + shift_, "os_imu").put(0.0).put(0.0).put(0.0).put(1.0).unknownCovariance(-1);  // -1: has no orientation
  for (int i = 3; i < 6; ++i) m.put(v[i] * kRadians);
  m.unknownCovariance();
  for (int i = 0; i < 3; ++i) m.put(v[i] * kGravity);
  m.unknownCovariance();
  file_->write(file_->imu, time + shift_, m);
  if (counts_.imu++ > 0) counts_.longestImuGap = std::max(counts_.longestImuGap, double(time - lastImu_) * 1e-9);
  lastImu_ = time;
}

void OusterRecording::close() {
  if (!file_) return;
  finishScan();
  file_->writer.close();
  file_.reset();
}

}  // namespace lio_sam_offline
