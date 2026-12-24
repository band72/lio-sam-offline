#pragma once
// Writes a real .mcap recording from samples.
#include <mcap/writer.hpp>
#include <stdexcept>

#include "cdr_writer.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// Topics /points, /imu and, if there are fixes, /fix. Each scan is logged when it ends, as a real driver would.
inline void writeBag(const std::string& path, const std::vector<LidarScan>& scans, const std::vector<ImuSample>& imu,
                     const std::vector<GnssFix>& fixes = {}) {
  mcap::McapWriter w;
  if (!w.open(path, mcap::McapWriterOptions("ros2")).ok()) throw std::runtime_error("cannot write " + path);
  mcap::Schema imuType("sensor_msgs/msg/Imu", "ros2msg", ""), cloudType("sensor_msgs/msg/PointCloud2", "ros2msg", "");
  w.addSchema(imuType);
  w.addSchema(cloudType);
  mcap::Channel imuTopic("/imu", "cdr", imuType.id), cloudTopic("/points", "cdr", cloudType.id);
  w.addChannel(imuTopic);
  w.addChannel(cloudTopic);
  const auto put = [&](const mcap::Channel& c, std::int64_t time, const std::vector<std::byte>& data) {
    mcap::Message m;
    m.channelId = c.id;
    m.logTime = m.publishTime = std::uint64_t(time);
    m.data = data.data();
    m.dataSize = data.size();
    if (!w.write(m).ok()) throw std::runtime_error("cannot write " + path);
  };
  const auto header = [](CdrWriter& c, std::int64_t ns) {
    c.header(std::int32_t(ns / 1000000000), std::uint32_t(ns % 1000000000), "sensor");
  };
  for (const auto& s : imu) {
    CdrWriter c;
    header(c, s.stampNs);
    const auto covariance = [&] {
      for (int i = 0; i < 9; ++i) c.put(0.0);
    };
    for (int i = 0; i < 4; ++i) c.put(s.orientation.coeffs()[i]);
    covariance();
    for (int i = 0; i < 3; ++i) c.put(s.angularVelocity[i]);
    covariance();
    for (int i = 0; i < 3; ++i) c.put(s.linearAcceleration[i]);
    covariance();
    put(imuTopic, s.stampNs, c.bytes);
  }
  for (const auto& s : scans) {
    std::vector<std::byte> data(22 * s.points.size());
    for (std::size_t i = 0; i < s.points.size(); ++i) {
      const auto& p = s.points[i];
      poke(data, 22 * i, p.x), poke(data, 22 * i + 4, p.y), poke(data, 22 * i + 8, p.z);
      poke(data, 22 * i + 12, p.intensity), poke(data, 22 * i + 16, p.ring), poke(data, 22 * i + 18, p.time);
    }
    CdrWriter c;
    header(c, s.stampNs);
    c.put<std::uint32_t>(1).put<std::uint32_t>(s.points.size()).put<std::uint32_t>(6);
    const Field fields[] = {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"ring", 16, 4}, {"time", 18, 7}};
    for (const auto& f : fields) c.str(f.name).put(f.offset).put(f.type).put<std::uint32_t>(1);
    c.put<std::uint8_t>(0).put<std::uint32_t>(22).put<std::uint32_t>(data.size());
    c.put<std::uint32_t>(data.size()).raw(data.data(), data.size()).put<std::uint8_t>(1);
    put(cloudTopic, s.stampNs + 100000000, c.bytes);
  }
  mcap::Schema fixType("sensor_msgs/msg/NavSatFix", "ros2msg", "");
  if (!fixes.empty()) w.addSchema(fixType);
  mcap::Channel fixTopic("/fix", "cdr", fixType.id);
  if (!fixes.empty()) w.addChannel(fixTopic);
  for (const auto& f : fixes) {
    CdrWriter c;
    header(c, f.stampNs);
    c.put<std::int8_t>(std::int8_t(f.status)).put<std::uint16_t>(1).put(f.latitude).put(f.longitude).put(f.altitude);
    put(fixTopic, f.stampNs, c.bytes);
  }
  w.close();
}

}  // namespace lio_sam_offline
