#pragma once
// Map coordinate systems, by EPSG code.
#include <Eigen/Core>
#include <string>
#include <vector>

namespace lio_sam_offline {

// The WGS 84 / UTM zone of a place.
int utmZone(double latitude, double longitude);

// All of these throw std::runtime_error unless `epsg` is a projected system in metres, such as UTM.
std::string crsName(int epsg);
std::string crsWkt(int epsg);  // as LAS files want it

// (latitude, longitude, height) in WGS 84 to and from (easting, northing, height). Heights stay above the WGS 84
// ellipsoid. toGrid() also throws if the first place is outside the area the system is made for.
std::vector<Eigen::Vector3d> toGrid(const std::vector<Eigen::Vector3d>& places, int epsg);
std::vector<Eigen::Vector3d> fromGrid(const std::vector<Eigen::Vector3d>& points, int epsg);

}  // namespace lio_sam_offline
