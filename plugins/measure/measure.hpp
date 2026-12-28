#pragma once
#include <string>
#include <vector>

#include <Eigen/Core>

#include "coordinates.hpp"

namespace lio_sam_offline {

// Measuring on the map as seen from above. Heights play no part, so a slope counts with its horizontal length.

enum class MeasureKind { Distance, Path, Area };

struct Measurement {
  MeasureKind kind = MeasureKind::Distance;
  std::vector<Eigen::Vector2d> at;  // metres, in the map's own frame
  bool done = false;                // takes no more places
};

double lengthOf(const Measurement& m);                                   // metres; of an area, all the way round
double areaOf(const Measurement& m);                                     // square metres; 0 unless it is an area
bool crossesItself(const Measurement& m);                                // an area whose size would mean nothing
double azimuth(const Eigen::Vector2d& from, const Eigen::Vector2d& to);  // degrees clockwise from the map's y, 0 to 360

// Such as "12.35 m", and "250.00 m²" with hectares or acres behind it when it is large.
std::string lengthText(double metres, const LengthUnit& unit);
std::string areaText(double squareMetres, const LengthUnit& unit);

// For a spreadsheet: tab-separated, one line each under a heading. `origin` is added to the coordinates.
std::string measurementTable(const std::vector<Measurement>& all, const Eigen::Vector2d& origin, const LengthUnit& unit);

}  // namespace lio_sam_offline
