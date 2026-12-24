#pragma once
// One recording file of any format. readBag() puts the files of a split recording together.
#include <cstddef>
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

struct BagTopic {
  std::string name, type;  // the type as ROS 2 writes it, such as sensor_msgs/msg/Imu
  std::size_t count = 0;   // messages, or 0 if the file does not say
};

struct BagMessage {
  std::int64_t time = 0;  // of recording, ns
  const BagTopic* topic = nullptr;
  Encoding encoding = Encoding::Ros2;
  const std::byte* data = nullptr;  // valid until the next call of next()
  std::size_t size = 0;
};

class BagSource {
 public:
  virtual ~BagSource() = default;
  std::string file;
  std::vector<BagTopic> topics;
  std::int64_t start = 0, end = 0;  // recording times of the first and last message; both 0 if empty

  // Which topics next() gives. Once, before the first next().
  virtual void select(const std::set<std::string>& names) = 0;
  // In order of recording time. False at the end. Throws std::runtime_error if the file is damaged.
  virtual bool next(BagMessage& out) = 0;
};

// Goes by what is in the file, not by its name. Throws std::runtime_error if it is not a recording or cannot be read.
std::unique_ptr<BagSource> openBagFile(const std::string& path);

// What openBagFile() chooses from. `path` is where to read, which for a compressed file is not `name`.
std::unique_ptr<BagSource> openMcap(const std::string& path, const std::string& name);
std::unique_ptr<BagSource> openSqlite(const std::string& path, const std::string& name);
std::unique_ptr<BagSource> openRos1(const std::string& path, const std::string& name);

// "sensor_msgs/Imu", as ROS 1 writes it, to "sensor_msgs/msg/Imu".
std::string ros2TypeName(const std::string& type);

}  // namespace lio_sam_offline
