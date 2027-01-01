#pragma once
// What went wrong, or nearly, while a recording was mapped. Written and exported by plugins/slam-log.
#include <cstdint>
#include <string>
#include <vector>

namespace lio_sam_offline {

struct Map;

// One thing that happened, over one scan or a stretch of consecutive ones.
struct SlamEvent {
  enum Kind { ImuRestart, FewFeatures, WeakGeometry, ScanSkipped, GpsUnused, GpsDisagrees };
  static constexpr int kKinds = 6;
  Kind kind = ScanSkipped;
  std::int64_t fromNs = 0, toNs = 0;     // recording time
  std::size_t firstScan = 0, scans = 1;  // scans are numbered from 1, as read
  std::string detail;
};

struct SlamLog {
  std::string recording, settings, version, made;  // of the run; any may be empty
  std::vector<SlamEvent> events;
};

const char* nameOf(SlamEvent::Kind kind);
const char* whatToDo(SlamEvent::Kind kind);
// Adds `event` of one scan, or lengthens the stretch of the same kind that ended at the scan before.
void note(SlamLog& log, SlamEvent event);
// The number of warnings in words, for the end of a run and for reports.
std::string describe(const SlamLog& log);

// Where an event was: the place on the path then, in metres of survey coordinates if the map has them.
struct SlamPlace {
  std::size_t keyframe = 0;
  double seconds = 0;  // after the first position of the path
  double x = 0, y = 0, z = 0;
};
SlamPlace placeOf(const Map& map, const SlamEvent& event);

// The map folder's own copy.
void writeSlamLog(const SlamLog& log, const std::string& path);
SlamLog readSlamLog(const std::string& path);
// To hand on: .csv, or .html for reading. Throws if the map has no log.
void exportSlamLog(const Map& map, const std::string& path);

}  // namespace lio_sam_offline
