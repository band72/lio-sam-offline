#include <cstdio>
#include <exception>
#include <string>

#include "lio_sam_offline/bag_summary.hpp"

using namespace lio_sam_offline;

namespace {

int info(const std::string& bag, const std::string& configPath) {
  const Config config = loadConfig(configPath);
  for (const auto& key : config.unknownKeys)
    std::fprintf(stderr, "warning: %s: unknown setting '%s'\n", configPath.c_str(), key.c_str());

  const BagSummary s = summarizeBag(bag, config);
  std::printf("lidar scans: %zu (%zu points, rings 0-%d, up to %.3f s per scan)\nIMU samples: %zu\nGNSS fixes: %zu\nlidar span: %.1f s\n",
              s.scans, s.points, s.maxRing, s.maxPointTime, s.imuSamples, s.fixes.size(), s.lidarSpan);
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
