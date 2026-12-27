#pragma once
// Packets of a small Ouster: 4 rings, or more, and 64 columns, 10 turns a second, in the LEGACY format.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "ouster_recording.hpp"

namespace lio_sam_offline {

struct MadeUpOuster {
  OusterFormat format;
  std::int64_t switchedOn = 5000000000;  // its clock at packet 0

  explicit MadeUpOuster(int rings = 4) {
    format.columns = format.columnsUsed = 64;
    format.columnsPerPacket = 16;
    format.beamOrigin = 0.012;
    for (int r = 0; r < rings; ++r) format.up.push_back(20 - 40. * r / (rings - 1)), format.side.push_back(r % 2 ? -3 : 3);
  }

  // 40 of them a second. Ring r measures 4 + r metres, but ring 2 nothing.
  std::vector<std::byte> lidar(int packet) const {
    std::vector<std::byte> out(format.lidarPacket());
    const auto put = [&](std::size_t at, auto value) { std::memcpy(&out[at], &value, sizeof value); };
    for (int i = 0; i < 16; ++i) {
      const std::size_t at = std::size_t(i) * format.columnSize();
      put(at, std::int64_t(switchedOn + std::int64_t(packet * 16 + i) * 1562500));
      put(at + 8, std::uint16_t(packet % 4 * 16 + i));
      put(at + 10, std::uint16_t(packet / 4));
      for (std::uint32_t r = 0; r < format.up.size(); ++r) {
        put(at + 16 + 12 * r, r == 2 ? 0u : (4 + r) * 1000);
        put(at + 16 + 12 * r + 6, std::uint16_t(100 + r));
      }
      put(at + format.columnSize() - 4, 0xFFFFFFFFu);
    }
    return out;
  }

  std::vector<std::byte> imu(int packet) const {
    std::vector<std::byte> out(OusterFormat::kImuPacket);
    const std::int64_t time = switchedOn + std::int64_t(packet) * 25000000;
    for (int i = 0; i < 3; ++i) std::memcpy(&out[std::size_t(8 * i)], &time, 8);
    const float v[] = {0, 0.5f, 1, 90, 0, -180};
    std::memcpy(&out[24], v, sizeof v);
    return out;
  }
};

}  // namespace lio_sam_offline
