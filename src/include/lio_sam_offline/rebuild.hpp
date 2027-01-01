#pragma once
#include <functional>
#include <string>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

struct RebuildOptions {
  // Meters. Of all points in a cube with sides this long, the one measured from closest by stays. 0: every point stays.
  double spacing = 0.05;
  // Also the scans between keyframes. Those that mapping skipped have no place on the path, and are left out in any case.
  bool everyScan = true;
  std::size_t mostPoints = 0;  // 0: as many as fit in this computer's memory
};
constexpr double kFinestSpacing = 0.005;           // meters
void checkRebuild(const RebuildOptions& options);  // throws std::runtime_error, saying what cannot work

struct RebuildProgress {
  std::size_t scansRead = 0, scansTotal = 0;  // total is 0 if the recording does not say
  std::int64_t stampNs = 0;
  std::size_t points = 0;  // so far
};

struct Rebuilt {
  Map map;
  std::size_t scans = 0;     // used
  std::size_t missing = 0;   // scans on the path that the recording does not have, or not with IMU data around them
  std::size_t measured = 0;  // points in the scans used, within the range of the settings
};

// Reads the recording that `map` was made from again, and puts all points of its scans where its path, as it is now, says that
// the scanner was. Nothing is matched, so the path stays exactly as it is, and so does everything else but the points.
// `config`: as for the run that made the map. `onProgress` may be empty; if it returns false, this stops and throws.
// Throws std::runtime_error, saying why, if the map does not know when its scans were, or the recording is another one.
Rebuilt rebuildMap(const Map& map, const std::string& bag, const Config& config, const RebuildOptions& options = {},
                   const std::function<bool(const RebuildProgress&)>& onProgress = {});

std::string describe(const Rebuilt& result);  // for the audit trail

}  // namespace lio_sam_offline
