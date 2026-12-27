#pragma once
// Trajectories from anywhere: the path of a map, a GNSS/INS processor's result, another program's path.
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// What the times of a trajectory count.
enum class Clock {
  Unix,      // seconds since 1970, UTC. Also any other clock that needs no conversion, such as a simulator's
  GpsWeek,   // seconds since Sunday 0:00 GPS time, as in SBET files. The week itself is not in the file
  UtcWeek,   // the same in UTC
  GpsEpoch,  // seconds since 1980-01-06, GPS time
};
// "unix", "gps-week", "utc-week" or "gps". Throws std::runtime_error for anything else.
Clock clockFrom(const std::string& text);

// How far GPS time is ahead of UTC.
int leapSeconds(double unixTime);
double gpsWeekSeconds(double unixTime);

struct TrackPoint {
  double time = 0;                                          // see Track::clock
  Eigen::Vector3d position = Eigen::Vector3d::Zero();       // see Track::frame
  Eigen::Vector3d rollPitchYaw = Eigen::Vector3d::Zero();   // radians, as in TrajectoryPoint
  Eigen::Vector3d sigma = Eigen::Vector3d::Zero();          // one standard deviation: east, north, up, in metres. 0: unknown
  Eigen::Vector3d attitudeSigma = Eigen::Vector3d::Zero();  // roll, pitch, heading, in radians. 0: unknown
  int quality = 0;                                          // of a GNSS solution, see qualityName(). 0: unknown
};
// As RTKLIB counts: 1 fixed, 2 float, 3 SBAS, 4 DGPS, 5 single, 6 PPP.
const char* qualityName(int quality);
// How accurate such a position usually is in each direction, in metres, for files that do not say.
double usualSigma(int quality);

struct Track {
  enum Frame {
    Local,   // metres, from an unknown place
    Places,  // latitude, longitude in degrees and height in metres: WGS 84. Yaw is from true east
    Grid,    // easting, northing and height in metres, in the system `epsg`. Yaw is from grid east
  } frame = Local;
  int epsg = 0;
  Clock clock = Clock::Unix;
  bool clockKnown = false;  // the file leaves no doubt about it
  bool attitude = false;    // whether rollPitchYaw means anything
  std::vector<TrackPoint> points;
  std::vector<std::string> notes;  // what had to be assumed when reading it, in sentences
};

// Which positions of a map's path to use.
struct Sampling {
  enum How {
    Keyframes,  // those the map is made of
    EveryScan,  // also the scans between them, if the map recorded those
    FixedRate,  // `rate` per second, interpolated between scans
  } how = Keyframes;
  double rate = 0;
};
Track trackOf(const Map& map, const Sampling& sampling = {});
// Only what is a fix. Accuracy is not in it.
Track trackOf(const std::vector<GnssFix>& fixes);
std::vector<GnssFix> fixesOf(const Track& track);  // in any frame but Local, with Unix times

// The same track in another frame. Throw std::runtime_error if it is Local.
Track asPlaces(const Track& track);
Track inGrid(const Track& track, int epsg);
// The coordinate system that a track has to be converted from to hold it against a map. Empty if none, or if it is the map's.
std::string convertedFrom(const Track& track, const Map& map);

// Changes the clock to Unix. Clocks that start every week get the week that is closest to `near`, a Unix time.
void useUnixTime(Track& track, double near);

// The track at a moment: on a smooth curve between the points around it. Nothing outside the track or where its
// points are more than `longestGap` seconds apart. `points` must be in order of time.
std::optional<TrackPoint> trackAt(const std::vector<TrackPoint>& points, double time, double longestGap);

// A track to hold the path of a map against, with times and positions as in that map.
struct Reference {
  std::vector<TrackPoint> points;  // in the map's coordinates: metres, minus `origin`
  bool attitude = false;
  // Whether it is in the same place as the map. If not, only the shapes can be compared.
  bool placed = false;
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  double longestGap = 2;  // seconds that may be bridged
};
struct ReferenceOptions {
  double timeOffset = 0;  // seconds to add to its times
  double margin = 5;      // seconds to keep before and after the map
};
// Throws std::runtime_error, saying why, if the track cannot belong to this map.
Reference referenceFor(const Map& map, const Track& track, const ReferenceOptions& options = {});

}  // namespace lio_sam_offline
