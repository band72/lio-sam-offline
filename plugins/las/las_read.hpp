#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// What a LAS or LAZ file holds beside the places of its points. Such a map is only for looking at and measuring.
struct LasInfo {
  std::uint64_t total = 0;                          // points in the file
  std::uint64_t noise = 0;                          // of those, noise or withheld: left out
  std::size_t every = 1;                            // one in this many of the others is kept
  std::vector<std::uint8_t> classes;                // one for each kept point; empty if the file sorts none
  std::vector<std::array<std::uint8_t, 3>> colors;  // red, green, blue; empty if it has none
  std::string system;                               // the name of its coordinate system, if it states one
  std::string note;                                 // what to tell about its units; empty: nothing
  double horizontal = 1;                            // metres in one of the file's units of x and y
};

// Reads .las or .laz: no path, `las` set, and x and y near zero with the rest in `origin`. At most `mostPoints` are kept,
// taken evenly from the whole file. Throws std::runtime_error if it cannot be read.
Map openLas(const std::string& path, std::size_t mostPoints = 20'000'000);

struct LasFrame {
  double horizontal = 1, vertical = 1;  // metres in one of the file's units
  std::string system, note;             // as in LasInfo
  bool verticalStated = false;          // else `vertical` is taken to be `horizontal`
};
// Throws std::runtime_error if the file cannot be read, or is in longitude and latitude.
LasFrame lasFrame(const std::string& path);

// The colour of a class of the LAS standard: ground, vegetation, building, water or bridge; others are grey.
std::array<unsigned char, 3> colorOfClass(std::uint8_t classOfPoint);

// Every point of the file but noise and withheld ones, in metres with its full coordinates, one at a time.
void forEachLasPoint(const std::string& path,
                     const std::function<void(const Eigen::Vector3d&, std::uint8_t classOfPoint)>& point);

}  // namespace lio_sam_offline
