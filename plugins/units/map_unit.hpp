#pragma once
#include <string>

#include "coordinates.hpp"
#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// The unit of a map comes from its source and is not chosen. See README.md.

bool hasControl(const Map& map);                   // a landmark has surveyed coordinates
Units unitsOfSystem(int epsg);                     // of this coordinate system; meters without one
Units unitsAfterControl(Units stated, int epsg);   // that stated for a control file, or else the system's
Units unitsAfterSystem(const Map& map, int epsg);  // after giving the map this system: control points keep theirs

// The unit of numbers given in this system (0: the map's own) with none stated: the map's, or another system's own.
Units unitsToRead(const Map& map, int epsg);

enum class UnitSource { LasFile, Control, System, Recording, Saved };
UnitSource unitSourceOf(const Map& map);   // Saved: recorded in the map folder, with no source that says so
std::string describeUnit(const Map& map);  // "US survey feet, from the control points"

// Throws std::runtime_error if `asked` is a unit of another length than the map's.
void requireUnit(const Map& map, Units asked);

std::string lengthText(double meters, const LengthUnit& unit, int decimals);  // "1.640 US ft"

}  // namespace lio_sam_offline
