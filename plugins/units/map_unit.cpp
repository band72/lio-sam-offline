#include "map_unit.hpp"

#include <algorithm>
#include <cstdio>
#include <stdexcept>

namespace lio_sam_offline {
bool hasControl(const Map& map) {
  return std::any_of(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return l.surveyed.has_value(); });
}

Units unitsOfSystem(int epsg) { return unitOf(Units::System, epsg).meters == 1 ? Units::Meters : Units::UsSurveyFeet; }

Units unitsAfterControl(Units stated, int epsg) { return stated == Units::System ? unitsOfSystem(epsg) : stated; }

Units unitsAfterSystem(const Map& map, int epsg) {
  return hasControl(map) ? unitsAfterControl(map.units, map.epsg) : unitsOfSystem(epsg);  // their numbers were read so
}

Units unitsToRead(const Map& map, int epsg) { return epsg != 0 && epsg != map.epsg ? Units::System : map.units; }

UnitSource unitSourceOf(const Map& map) {
  if (map.las) return UnitSource::LasFile;
  if (hasControl(map)) return UnitSource::Control;
  const double meters = unitOf(map.units, map.epsg).meters;
  if (map.epsg != 0 && meters == unitOf(Units::System, map.epsg).meters) return UnitSource::System;
  return map.epsg == 0 && meters == 1 ? UnitSource::Recording : UnitSource::Saved;
}

std::string describeUnit(const Map& map) {
  const std::string name = unitOf(map.units, map.epsg).name;
  switch (unitSourceOf(map)) {
    case UnitSource::LasFile: return name + ", from the LAS file";
    case UnitSource::Control: return name + ", from the control points";
    case UnitSource::System: return name + ", from the coordinate system EPSG:" + std::to_string(map.epsg);
    case UnitSource::Recording: return name + ", as the recording is";
    case UnitSource::Saved: break;
  }
  return name + ", as saved with the map";
}

void requireUnit(const Map& map, Units asked) {
  if (asked == Units::System || unitOf(asked, 0).meters == unitOf(map.units, map.epsg).meters) return;
  throw std::runtime_error("the map is in " + describeUnit(map) +
                           ". It is not converted: give survey control or a coordinate system in the other unit");
}

std::string lengthText(double meters, const LengthUnit& unit, int decimals) {
  char text[64];
  std::snprintf(text, sizeof text, "%.*f %s", decimals, meters / unit.meters, unit.label);
  return text;
}

}  // namespace lio_sam_offline
