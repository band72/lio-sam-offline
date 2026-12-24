#pragma once
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// How far the path is from GPS, in metres.
struct GpsFit {
  std::size_t compared = 0, used = 0;  // path positions with GPS at that time, and those not left out as outliers
  double horizontalMedian = 0, horizontalRmse = 0, horizontal95 = 0, horizontalMax = 0;  // over all compared
  double verticalMedian = 0, verticalRmse = 0;
  bool fitted = false;  // the path was first moved onto GPS, so only its shape was compared
};

struct Georeferenced {
  Map map;  // a new map, with `origin` and `epsg` set
  GpsFit fit;
};

// Turns and shifts the whole map to its place on Earth. It is not tilted, scaled or bent: gravity levels it
// better than GPS heights would. `epsg` 0 means the system
// of the map's control points if that is known, or else the UTM zone. `antenna` is the GPS antenna's position in the
// lidar's axes. Heights are above the WGS 84 ellipsoid, as GPS receivers report them in ROS.
// Throws std::runtime_error, saying why, if GPS cannot place the map.
Georeferenced georeference(const Map& map, const std::vector<GnssFix>& fixes, int epsg = 0,
                           const Eigen::Vector3d& antenna = Eigen::Vector3d::Zero());

// Compares without changing the map: in place if it has a coordinate system, or after fitting it.
// Throws like georeference().
GpsFit compareWithGps(const Map& map, const std::vector<GnssFix>& fixes,
                      const Eigen::Vector3d& antenna = Eigen::Vector3d::Zero());

// Adds surveyed points from a CSV file (see readLandmarks()) whose coordinates are in this system and unit. If the map
// has no system yet, this becomes the one its control points are in, and Adjust will put the map there.
// Throws std::runtime_error if the map or its other points are in another system.
void importControl(Map& map, const std::string& csv, int epsg = 0, Units units = Units::System);

}  // namespace lio_sam_offline
