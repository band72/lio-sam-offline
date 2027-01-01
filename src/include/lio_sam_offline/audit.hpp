#pragma once
#include "coordinates.hpp"
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace lio_sam_offline {

struct Map;

// The audit trail of a map: what was done to it, when, by whom and why. It is kept as audit-trail.csv in the map folder, one line
// for each step. A line ends in the SHA-256 of all that is before it in the line, which includes that of the line before. So
// whoever changes, adds or removes a line in the middle breaks the chain. The end can still be cut off, or all of it written
// anew: only a fingerprint() that is also kept elsewhere shows that.

// Lowercase hexadecimal.
std::string sha256(const std::string& text);

struct AuditFile {
  std::string name;  // without its folder
  std::uint64_t bytes = 0;
  std::string sha256;
};
AuditFile fingerprintFile(const std::string& path);  // of just this one. Throws as below
// Of a file, of all files of the recording that it is part of, or of each file in a folder. Throws std::runtime_error if one
// cannot be read.
std::vector<AuditFile> fingerprint(const std::string& path);

// One line, as it was written. Lengths are in meters and times in seconds, whatever units the map is shown in.
struct AuditStep {
  std::size_t number = 0;
  std::string time;  // UTC, by the clock of the computer
  std::string step;  // what kind: see titleOf()
  std::string details, reason;
  std::vector<std::size_t> about;  // the steps that this one undoes, or gives the reason for
  std::string by, program;         // who, on which computer; and the version
  std::string from, to;            // the first and last position of the path that moved or left
  std::string fromTime, toTime;    // when they were recorded
  std::string horizontal, height;  // the most that a position moved; height with its sign
  std::string points;              // surveyed points that moved with the path: their errors before and after
  std::vector<AuditFile> files;    // that were read or written
  std::string previous, sha256;
};
bool isByHand(const AuditStep& step);        // the operator decided where the path goes, not a measurement
std::string titleOf(const AuditStep& step);  // for people

struct AuditTrail {
  std::vector<std::string> lines;  // exactly as in the file, without its heading
  bool empty() const { return lines.empty(); }
  std::vector<AuditStep> steps() const;
  std::string fingerprint() const;  // the hash of the last step
};

struct AuditNote {
  std::string step, details, reason;
  std::string by;  // a name to go with the login; may be empty
  std::vector<AuditFile> files;
  std::vector<std::size_t> about;
};
// Adds a step. With the map before and after it, also where the path moved and by how much, and what that did to the errors at
// surveyed points. A trail that begins with anything but the run that made the map says first that it does not know the rest.
void record(AuditTrail& trail, const AuditNote& note, const Map* before = nullptr, const Map* after = nullptr);

// What differs between two lists of landmarks, for the details of a step.
std::string describeLandmarkChange(const Map& before, const Map& after);

// Edits by hand that were not undone and for which no reason was given.
std::vector<std::size_t> withoutReason(const AuditTrail& trail);

// Both say what is wrong, one sentence each. Empty: nothing.
std::vector<std::string> checkTrail(const AuditTrail& trail);  // whether the chain is whole
// Whether the map's files are those that the last save wrote. Nothing if the trail does not say.
std::vector<std::string> checkFiles(const AuditTrail& trail, const std::string& folder);
// The step whose fingerprint this is, or 0.
std::size_t stepWith(const AuditTrail& trail, const std::string& fingerprint);

constexpr const char* kAuditFile = "audit-trail.csv";
AuditTrail readTrail(const std::string& folder);  // empty if there is none
void writeTrail(const AuditTrail& trail, const std::string& path);
// Writes the trail over the one in the folder of a saved map, for steps that did not change the map. Returns why not, if the
// folder has no trail, or one with steps that `trail` does not have, or cannot be written; empty if it did.
std::string addToFolder(const AuditTrail& trail, const std::string& folder);
// Adds a step that names those that were added to the trail in `folder` since `trail` was read, if any.
void recordForeignSteps(AuditTrail& trail, const std::string& folder);

// A web page that needs no other files, made to be printed: what was checked, edits by hand, files, and every step.
std::string auditReport(const AuditTrail& trail, const std::string& map, const std::vector<std::string>& problems,
                        bool filesChecked, const LengthUnit& unit = LengthUnit{1, "m", "meters"});
// A move that a step stores in meters, as text in this unit.
std::string moveIn(const std::string& meters, const LengthUnit& unit);
// .csv: the trail itself. Otherwise the web page.
void exportTrail(const AuditTrail& trail, const std::string& map, const std::vector<std::string>& problems, bool filesChecked,
                 const std::string& path, const LengthUnit& unit = LengthUnit{1, "m", "meters"});

std::string programVersion();  // with the source revision, if it is known

}  // namespace lio_sam_offline
