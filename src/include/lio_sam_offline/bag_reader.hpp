#pragma once
#include <functional>
#include <string>
#include <vector>

#include "lio_sam_offline/config.hpp"

namespace lio_sam_offline {

// Handlers left empty are skipped. An empty gnss topic means "any NavSatFix topic".
struct BagHandlers {
  std::string lidarTopic, imuTopic, gnssTopic;
  std::function<void(const LidarScan&)> onLidar;
  std::function<void(const ImuSample&)> onImu;
  std::function<void(const GnssFix&)> onGnss;
};

// The functions below take a ROS 2 recording (.mcap, or .db3 from SQLite), a ROS 1 .bag, or a folder with one of them.
// If it was split into parts, choosing the folder or any part means all of it. Files count as parts if metadata.yaml
// lists them, or if they are numbered and each starts where another ends.

// The files that make up the recording, in order of time.
std::vector<std::string> recordingFiles(const std::string& path);

// Reads a recording in recorded time order.
// Throws std::runtime_error if it cannot be read or a requested lidar/IMU topic is absent.
void readBag(const std::string& path, const BagHandlers& handlers);

// Where the recording lacks a topic in the settings but has just one of that kind, uses that one.
void findTopics(const std::string& path, Config& config);

// Messages recorded on `topic`, or 0 if the bag does not say. Does not read the messages.
std::size_t countMessages(const std::string& path, const std::string& topic);

}  // namespace lio_sam_offline
