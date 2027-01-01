# Georeference

Puts maps in real coordinates: coordinate systems, units, and fitting a map to GPS.

| File | Purpose |
|---|---|
| [coordinates](coordinates.hpp) | Every projected EPSG system in meters or US survey feet, from the PROJ library's database |
| [georeference](georeference.hpp) | Fits a map to GPS, compares a map with GPS, and reads control points in any system and unit |
| [system_picker](system_picker.hpp) | The drop-downs for coordinate systems and units. Qt; part of the viewer |
| [georeference_dialog](georeference_dialog.hpp) | The dialogs that use them. Qt; part of the viewer |

How to use it: [docs/guide/georeference.md](../../docs/guide/georeference.md).

## Units
Which unit a map is in is decided by its source: see [units](../units/README.md).

Everything inside the program and in map folders is in meters, also for systems in feet: `toGrid()` returns meters, and
`Map::origin` is in meters. `Map::units` says what people and other programs see. Convert with `unitOf()` only where numbers
are shown, typed, read or written.

## Not offered
- Systems without eastings and northings, such as latitude and longitude.
- Systems in other units, such as the international foot (0.3048 m). It differs from the US survey foot by 2 parts in a million:
  over 1 m at the coordinates of many US states.
- Systems that count west or south. The map would come out mirrored or turned.

Tests: [test_survey.cpp](../../tests/test_survey.cpp) and the viewer's tests.
