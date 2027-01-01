#pragma once
// Map coordinate systems, by EPSG code.
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/units.hpp"

namespace lio_sam_offline {

// The WGS 84 / UTM zone of a place.
int utmZone(double latitude, double longitude);

struct CoordinateSystem {
  int epsg;
  std::string name, area;
  bool feet;                        // US survey feet; otherwise meters
  double west, south, east, north;  // degrees; `west` is more than `east` across the 180th meridian
  bool covers(double latitude, double longitude) const;
};
// Every current system that maps can be in: projected, eastings and northings, in meters or US survey feet.
// By name. Read from the PROJ library's database on first use, in about 0.3 s.
const std::vector<CoordinateSystem>& coordinateSystems();

struct LengthUnit {
  double meters;      // in one of these
  const char* label;  // short, for behind numbers
  const char* name;
};
LengthUnit unitOf(Units units, int epsg);  // `epsg` 0: none
// The meters behind a box that shows a length in a unit of `meters`: exactly `stored` while its number is untouched.
double fromBox(double shown, double stored, double meters, int decimals);

// What a system given as WKT or "EPSG:code" counts in: meters in one of its units. Nothing if it cannot be understood.
struct SystemUnits {
  double horizontal = 1, vertical = 1;
  bool degrees = false;  // longitude and latitude
  std::string name;
  bool verticalStated = false;  // else `vertical` is taken to be `horizontal`
};
std::optional<SystemUnits> unitsOfSystem(const std::string& definition);

// All of these throw std::runtime_error unless `epsg` is a system as in coordinateSystems(); it may be a retired one.
std::string crsName(int epsg);
// As LAS files want it, changed to `units` if the system itself has others.
std::string crsWkt(int epsg, Units units = Units::System);

// (latitude, longitude, height) in WGS 84 to and from (easting, northing, height), in meters whatever the system's
// unit is. Heights stay above the WGS 84 ellipsoid. toGrid() also throws if the first place is outside the area the
// system is made for.
std::vector<Eigen::Vector3d> toGrid(const std::vector<Eigen::Vector3d>& places, int epsg);
std::vector<Eigen::Vector3d> fromGrid(const std::vector<Eigen::Vector3d>& points, int epsg);

}  // namespace lio_sam_offline
