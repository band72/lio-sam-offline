#pragma once
// One log of every error that the viewer or the command line reports. See README.md.
#include <string>
#include <vector>

namespace lio_sam_offline {

struct ErrorEntry {
  std::string time;     // UTC, 2027-01-01T12:00:00Z; filled in by logError() if empty
  std::string where;    // what was being done: "viewer: Adjusting", "lio-sam-offline adjust"
  std::string about;    // the name of the map or recording, not its path; may be empty
  std::string message;  // on one line
};

inline constexpr int kErrorsKept = 2000;  // the oldest go

// LIO_SAM_ERROR_LOG, or errors.csv in $XDG_STATE_HOME/lio-sam-offline, or in ~/.local/state/lio-sam-offline.
// Windows: in %LOCALAPPDATA%/lio-sam-offline.
std::string errorLogPath();
// Adds `entry` to the log. Never throws: if the log cannot be written, the error is still reported as it was.
void logError(ErrorEntry entry, const std::string& path = errorLogPath());
std::vector<ErrorEntry> readErrorLog(const std::string& path = errorLogPath());  // oldest first; none without a file
// To hand on: .csv, or .html for reading, newest first. Throws for another ending or a file that cannot be written.
void exportErrorLog(const std::vector<ErrorEntry>& entries, const std::string& path);

}  // namespace lio_sam_offline
