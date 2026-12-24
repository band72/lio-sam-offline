#pragma once
#include <functional>
#include <string>

#include "lio_sam_offline/config.hpp"

namespace lio_sam_offline {

// Handlers left empty are skipped. An empty gnss topic means "any NavSatFix topic".
struct BagHandlers {
  std::string lidarTopic, imuTopic, gnssTopic;
  std::function<void(const LidarScan&)> onLidar;
  std::function<void(const ImuSample&)> onImu;
  std::function<void(const GnssFix&)> onGnss;
};

// Reads a .mcap file, or a ROS 2 bag folder holding exactly one, in recorded time order.
// Throws std::runtime_error if it cannot be read or a requested lidar/IMU topic is absent.
void readBag(const std::string& path, const BagHandlers& handlers);

// Where the recording lacks a topic in the settings but has just one of that kind, uses that one.
void findTopics(const std::string& path, Config& config);

// Messages recorded on `topic`, or 0 if the bag does not say. Does not read the messages.
std::size_t countMessages(const std::string& path, const std::string& topic);

}  // namespace lio_sam_offline
