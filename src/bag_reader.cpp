#include "lio_sam_offline/bag_reader.hpp"

#include <filesystem>
#include <mcap/reader.hpp>
#include <set>
#include <stdexcept>

#include "../plugins/sensors/sensors.hpp"

namespace lio_sam_offline {
namespace {

std::filesystem::path findMcap(const std::filesystem::path& path) {
  if (!std::filesystem::is_directory(path)) return path;
  std::filesystem::path found;
  for (const auto& entry : std::filesystem::directory_iterator(path)) {
    if (entry.path().extension() != ".mcap") continue;
    if (!found.empty()) throw std::runtime_error(path.string() + ": split bags are not supported yet");
    found = entry.path();
  }
  if (found.empty()) throw std::runtime_error(path.string() + ": no .mcap file found");
  return found;
}

struct Topics {
  std::set<std::string> lidar, imu;
};

Topics topicsOf(const mcap::McapReader& reader) {
  Topics out;
  for (const auto& [id, channel] : reader.channels()) {
    const auto schema = reader.schema(channel->schemaId);
    if (schema && isLidarType(schema->name)) out.lidar.insert(channel->topic);
    if (schema && schema->name == "sensor_msgs/msg/Imu") out.imu.insert(channel->topic);
  }
  return out;
}

}  // namespace

void readBag(const std::string& path, const BagHandlers& handlers) {
  const auto file = findMcap(path).string();
  const auto check = [&](const mcap::Status& status) {
    if (!status.ok()) throw std::runtime_error(file + ": " + status.message);
  };
  mcap::McapReader reader;
  check(reader.open(file));
  check(reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan));

  const auto wants = [&](const std::string& topic, const std::string& type) {
    if (isLidarType(type)) return handlers.onLidar && topic == handlers.lidarTopic;
    if (type == "sensor_msgs/msg/Imu") return handlers.onImu && topic == handlers.imuTopic;
    if (type == "sensor_msgs/msg/NavSatFix")
      return handlers.onGnss && (handlers.gnssTopic.empty() || topic == handlers.gnssTopic);
    return false;
  };
  bool haveLidar = false, haveImu = false;
  for (const auto& [id, channel] : reader.channels()) {
    const auto schema = reader.schema(channel->schemaId);
    if (!schema || !wants(channel->topic, schema->name)) continue;
    haveLidar |= isLidarType(schema->name);
    haveImu |= schema->name == "sensor_msgs/msg/Imu";
  }
  const auto missing = [&](const char* what, const std::string& topic, const std::set<std::string>& there) {
    std::string text = file + ": no " + what + " topic '" + topic + "'";
    for (const auto& t : there) text += (t == *there.begin() ? "; it has " : ", ") + t;
    throw std::runtime_error(text);
  };
  const Topics topics = topicsOf(reader);
  if (handlers.onLidar && !haveLidar) missing("lidar", handlers.lidarTopic, topics.lidar);
  if (handlers.onImu && !haveImu) missing("IMU", handlers.imuTopic, topics.imu);

  mcap::ReadMessageOptions options;
  options.readOrder = mcap::ReadMessageOptions::ReadOrder::LogTimeOrder;
  // Read errors arrive through this callback; surface them instead of returning a partial bag.
  mcap::Status problem;
  auto messages = reader.readMessages(
      [&](const mcap::Status& s) {
        if (problem.ok()) problem = s;
      },
      options);
  for (const auto& view : messages) {
    check(problem);
    if (!view.schema || !wants(view.channel->topic, view.schema->name)) continue;
    const auto* data = view.message.data;
    const auto size = view.message.dataSize;
    if (view.schema->name == "sensor_msgs/msg/Imu")
      handlers.onImu(decodeImu(data, size));
    else if (isLidarType(view.schema->name))
      handlers.onLidar(decodeLidar(view.schema->name, data, size));
    else
      handlers.onGnss(decodeNavSatFix(data, size));
  }
  check(problem);
}

void findTopics(const std::string& path, Config& config) {
  mcap::McapReader reader;
  if (!reader.open(findMcap(path).string()).ok() || !reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan).ok()) return;
  const Topics topics = topicsOf(reader);
  const auto settle = [](std::string& wanted, const std::set<std::string>& there) {
    if (!there.count(wanted) && there.size() == 1) wanted = *there.begin();
  };
  settle(config.pointCloudTopic, topics.lidar);
  settle(config.imuTopic, topics.imu);
}

std::size_t countMessages(const std::string& path, const std::string& topic) {
  mcap::McapReader reader;
  if (!reader.open(findMcap(path).string()).ok() || !reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan).ok()) return 0;
  std::size_t count = 0;
  if (const auto statistics = reader.statistics())
    for (const auto& [id, messages] : statistics->channelMessageCounts)
      if (const auto channel = reader.channel(id); channel && channel->topic == topic) count += messages;
  return count;
}

}  // namespace lio_sam_offline
