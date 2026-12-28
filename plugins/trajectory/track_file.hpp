#pragma once
// Trajectory files of other programs.
#include <string>
#include <vector>

#include "lio_sam_offline/units.hpp"
#include "track.hpp"

namespace lio_sam_offline {

struct TrackFileOptions {
  // For files whose coordinates are eastings and northings; those with latitudes and longitudes need neither.
  int epsg = 0;                 // 0: unknown
  Units units = Units::System;  // of the coordinates and heights
  std::optional<Clock> clock;   // empty: as the format says, or else guessed from the numbers
  std::string accuracy;         // for SBET: the SMRMSG file with its accuracy. Empty: the one beside it, if there is one
};

// Reads, by content and file name:
//   SBET (.sbet, .out), with its SMRMSG accuracy file          Applanix POSPac and many others
//   RTKLIB solutions (.pos)
//   NMEA 0183 logs with GGA sentences (.nmea, .gga, .txt)      GNSS receivers
//   text with named columns (.csv, .txt)                       our own, and most programs' exports
//   TUM (.tum, .txt): time x y z qx qy qz qw                   SLAM programs, evo
//   a map folder of this program
// Throws std::runtime_error, naming the file and the line, if it cannot.
Track readTrack(const std::string& path, const TrackFileOptions& options = {});

struct TrackFormat {
  const char* extension;
  const char* name;
  bool needsPlace;  // only for tracks with a coordinate system
};
const std::vector<TrackFormat>& trackFormats();  // that writeTrack() knows

// Writes the format that the extension stands for: .csv, .sbet (and .smrmsg beside it if the accuracy is known), .tum,
// .dxf, .kml or .geojson. Coordinates are in `units` where the format does not prescribe them. Existing files are replaced only
// once the new one is complete. Returns the files written.
// `closed`: draws a line from the end back to the start. Only for files that hold a line, see drawsLine(): in the others it
// would be a position where the scanner never was.
std::vector<std::string> writeTrack(const Track& track, const std::string& path, Units units = Units::System,
                                    bool closed = false);
bool drawsLine(const std::string& path);  // .dxf, .kml and .geojson

}  // namespace lio_sam_offline
