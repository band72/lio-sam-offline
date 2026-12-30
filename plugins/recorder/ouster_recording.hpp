#pragma once
// Writes what an Ouster lidar sends over the network to an .mcap recording. No network here: see ouster_sensor.hpp.
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lio_sam_offline {

// How the sensor scans, as it says itself. Packets in the LEGACY format.
struct OusterFormat {
  int columns = 1024, columnsPerPacket = 16;
  int columnsUsed = 1024;        // fewer than `columns` if it scans only part of the circle
  double beamOrigin = 0;         // distance from the axis at which the beams start, m
  std::vector<double> up, side;  // of each ring, degrees

  int rings() const { return int(up.size()); }
  std::size_t columnSize() const { return 16 + 12 * up.size() + 4; }
  std::size_t lidarPacket() const { return std::size_t(columnsPerPacket) * columnSize(); }
  static constexpr std::size_t kImuPacket = 48;
};

struct OusterCounts {
  std::size_t scans = 0, whole = 0, imu = 0;  // whole: without a missing column
  double longestImuGap = 0;                   // s
  double seconds = 0;                         // from the first scan to the last

  // The first and last scan are seldom whole.
  bool lostData() const { return whole + 2 < scans || longestImuGap > 0.05; }
};

// Topics /ouster/points and /ouster/imu, as from Ouster's ROS 2 driver with points in the frame os_lidar.
class OusterRecording {
 public:
  // Throws std::runtime_error if the file cannot be written.
  OusterRecording(const std::string& path, OusterFormat format);
  ~OusterRecording();

  // Packets of the sizes above. `receivedNs`: this computer's time, to which everything is moved, because the sensor may
  // count from when it was switched on. Both throw std::runtime_error if the recording cannot go on.
  void addLidar(const std::byte* packet, std::int64_t receivedNs);
  void addImu(const std::byte* packet);  // left out before the first lidar packet

  const OusterCounts& counts() const { return counts_; }
  void close();  // writes the last scan and ends the file

 private:
  struct File;
  void finishScan();

  OusterFormat format_;
  std::unique_ptr<File> file_;
  std::vector<double> turn_;        // of each column, radians
  std::vector<double> x_, y_, z_;   // direction of each column and ring; z of each ring
  std::vector<std::byte> columns_;  // of the scan that is coming in
  int frame_ = -1;
  bool started_ = false;
  std::int64_t shift_ = 0, lastLidar_ = 0, lastImu_ = 0, firstScan_ = 0;
  OusterCounts counts_;
};

}  // namespace lio_sam_offline
