#pragma once
// The settings a run used, by sensor, as RUN-Config.md and the viewer's Config tab. See README.md.
#include <string>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/slam_log.hpp"

namespace lio_sam_offline {

// The settings back from settingsLine(), as the SLAM log keeps it. Throws std::runtime_error if it cannot be read.
Config configFromSettingsLine(const std::string& line);

// In Markdown: the run, if given, then a table per sensor and stage, marking what differs from LIO-SAM's defaults.
std::string runConfigText(const Config& config, const SlamLog* run = nullptr);

// The same for the settings the map was made with, from its SLAM log; empty if it has none.
// Throws std::runtime_error if they cannot be read.
std::string runConfigOfMap(const Map& map);

// Writes runConfigOfMap() to RUN-Config.md in `folder`, made if need be; nothing if it is empty. Throws if it cannot.
void writeRunConfig(const Map& map, const std::string& folder);

}  // namespace lio_sam_offline
