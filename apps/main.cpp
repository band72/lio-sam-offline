#include <algorithm>
#include <cstdio>
#include <exception>
#include <string>

#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/config.hpp"

using namespace lio_sam_offline;

namespace {

int info(const std::string& bag, const std::string& configPath) {
  const Config config = loadConfig(configPath);
  for (const auto& key : config.unknownKeys)
    std::fprintf(stderr, "warning: %s: unknown setting '%s'\n", configPath.c_str(), key.c_str());

  std::size_t scans = 0, imu = 0, fixes = 0, points = 0;
  int maxRing = -1;
  float maxTime = 0;
  std::int64_t first = 0, last = 0;
  BagHandlers h;
  h.lidarTopic = config.pointCloudTopic;
  h.imuTopic = config.imuTopic;
  h.onLidar = [&](const LidarScan& s) {
    if (!scans++) first = s.stampNs;
    last = s.stampNs;
    points += s.points.size();
    for (const auto& p : s.points) {
      maxRing = std::max(maxRing, int{p.ring});
      maxTime = std::max(maxTime, p.time);
    }
  };
  h.onImu = [&](const ImuSample&) { ++imu; };
  h.onGnss = [&](const GnssFix&) { ++fixes; };
  readBag(bag, h);
  std::printf("lidar scans: %zu (%zu points, rings 0-%d, up to %.3f s per scan)\nIMU samples: %zu\nGNSS fixes: %zu\nlidar span: %.1f s\n",
              scans, points, maxRing, maxTime, imu, fixes, static_cast<double>(last - first) * 1e-9);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 5 || std::string(argv[1]) != "info" || std::string(argv[3]) != "--config") {
    std::fprintf(stderr, "usage: lio-sam-offline info BAG --config PARAMS.yaml\n");
    return 2;
  }
  try {
    return info(argv[2], argv[4]);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
