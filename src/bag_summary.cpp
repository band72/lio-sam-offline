#include "lio_sam_offline/bag_summary.hpp"

#include <algorithm>

#include "../plugins/sensors/sensors.hpp"
#include "lio_sam_offline/bag_reader.hpp"

namespace lio_sam_offline {

BagSummary summarizeBag(const std::string& bag, const Config& config) {
  BagSummary s;
  std::int64_t first = 0;
  BagHandlers h;
  h.lidarTopic = config.pointCloudTopic;
  h.imuTopic = config.imuTopic;
  h.onLidar = [&](const LidarScan& scan) {
    if (!s.scans) checkSensor(scan, config);
    if (!s.scans++) first = scan.stampNs;
    s.lidarSpan = static_cast<double>(scan.stampNs - first) * 1e-9;
    s.points += scan.points.size();
    for (const auto& p : scan.points) {
      s.maxRing = std::max(s.maxRing, int{p.ring});
      s.maxPointTime = std::max(s.maxPointTime, p.time);
    }
  };
  h.onImu = [&](const ImuSample&) { ++s.imuSamples; };
  h.onGnss = [&](const GnssFix& fix) { s.fixes.push_back(fix); };
  readBag(bag, h);
  return s;
}

}  // namespace lio_sam_offline
