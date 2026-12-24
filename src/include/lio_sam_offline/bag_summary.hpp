#pragma once
#include <cstddef>
#include <string>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

struct BagSummary {
  std::size_t scans = 0, points = 0, imuSamples = 0;
  int maxRing = -1;
  float maxPointTime = 0;  // seconds
  double lidarSpan = 0;    // seconds
  std::vector<GnssFix> fixes;
};

BagSummary summarizeBag(const std::string& bag, const Config& config);

}  // namespace lio_sam_offline
