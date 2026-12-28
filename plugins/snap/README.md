# Snap

Finds the building corner, or the centre of a pole or other round thing, near a click in the map seen from above. The
[measuring tool](../measure/) uses it. In the viewer: **Tools → Snap to corners and centres** (F3).

| File | Purpose |
|---|---|
| [snap](snap.hpp) | `snapTo()`: what a click takes. No Qt or VTK |
| [snap_marker](snap_marker.hpp) | Shows that over the map: square, circle, diamond or cross. VTK |

The switch and the mouse are in [measure_window](../measure/measure_window.cpp). How to use it:
[docs/guide/viewer.md](../../docs/guide/viewer.md#snap).

## How it finds them
1. Only points 0.5 to 2.5 m above the lowest one nearby count, in cells of 5 cm. That leaves out the ground, roofs and treetops.
2. **Centre:** a connected group that fits a circle, with a radius up to 3 m and about half of it scanned.
3. **Corner:** otherwise, lines are fitted to the walls. Two that meet at 30° or more, and both reach the place where they cross, make
   a corner. The points right at the corner are left out of the fit, because scans round it off.
4. The nearest of landmark, corner and centre counts. A plain wall counts only if there is none of them. Otherwise there is nothing.

The same click always gives the same place: the random numbers in the fit start from a fixed seed.

Tests: [test_snap.cpp](../../tests/test_snap.cpp) and `measuringSnapsToCornersAndCentres`, `snapMarkerSaysWhatItFound` in the viewer's
tests.
