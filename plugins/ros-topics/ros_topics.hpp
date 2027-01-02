#pragma once
// What a data file holds, and where it disagrees with the settings, as ROSTOPICS.md. See README.md.
#include <string>

#include "lio_sam_offline/config.hpp"

namespace lio_sam_offline {

// In Markdown. A recording (.bag, .mcap, .db3, or a folder of one): its topics, first scans and IMU readings, and with
// `settings` where they disagree. Any other file the program opens (.las, .laz, .ply, .pcd) and .pcap: its header.
// Throws std::runtime_error if the file cannot be read.
std::string describeDataFile(const std::string& path, const Config* settings = nullptr);

// Writes describeDataFile() to ROSTOPICS.md in `folder`, made if need be, and returns that file's path.
// Throws std::runtime_error if it cannot be read or written.
std::string writeRosTopics(const std::string& path, const Config* settings, const std::string& folder);
// Writes `text`, as describeDataFile() gave it earlier, to ROSTOPICS.md in `folder`, and returns that file's path.
std::string writeRosTopicsText(const std::string& text, const std::string& folder);

}  // namespace lio_sam_offline
