# Snap

Finds the building corner, or the centre of a pole or other round thing, near a click in the map. The
[measuring tool](../measure/) and **Place landmark** use it. In the viewer: **Tools → Snap to corners and centres** (F3).

| File | Purpose |
|---|---|
| [snap](snap.hpp) | `snapTo()`: what a click takes. No Qt or VTK |
| [snap_landmark](snap_landmark.hpp) | `snapLandmark()`: the same for a landmark, with its height and the scan that saw it. No Qt or VTK |
| [snap_marker](snap_marker.hpp) | Shows that over the map: square, circle, diamond, cross or plus. VTK |
| [snap_window](snap_window.cpp) | The switch in the viewer's window, the mouse while placing landmarks, and what a click takes in 3D |

The mouse while measuring is in [measure_window](../measure/measure_window.cpp). How to use it:
[docs/guide/viewer.md](../../docs/guide/viewer.md#snap).

## How it finds them
1. Only points 0.5 to 2.5 m above the lowest one nearby count, in cells of 5 cm. That leaves out the ground, roofs and treetops.
2. **Centre:** a connected group that fits a circle, with a radius up to 3 m and about half of it scanned.
3. **Corner:** otherwise, lines are fitted to the walls. Two that meet at 30° or more, and both reach the place where they cross, make
   a corner. The points right at the corner are left out of the fit, because scans round it off.
4. The nearest of landmark, corner and centre counts. A plain wall counts only if there is none of them. Otherwise there is nothing.

The same click always gives the same place: the random numbers in the fit start from a fixed seed.

## In 3D
On screen, within 10 pixels of the mouse: a landmark; otherwise the corner or centre whose foot is there; otherwise the scanned point
under the mouse. The corner or centre is looked for around that point with `snapLandmark()`, so it needs a map with scan records.
**Place landmark** is less strict: a click anywhere up a corner or pole takes its foot.

## Landmarks
- **Only corners and centres.** A place on a plain wall cannot be found again.
- **One visit at a time.** Drift can show an object once per visit, and a landmark on both is what lets Adjust close the gap. So the
  object is found again in only the scans within 30 m of path around the visit of the point nearest the mouse. If that
  visit stayed far away and one that came at least 10 m closer shows the object within 10 cm of there, the closer one is used. All scans
  count only if the visit did not see enough.
- **Height:** the lowest around the foot where at least 5 points lie within 10 cm, also if the height slice hides them.

Tests: [test_snap.cpp](../../tests/test_snap.cpp) and `measuringSnapsToCornersAndCentres`, `landmarksSnapToCornersAndCentres`,
`snapsIn3d`, `snapMarkerSaysWhatItFound` in the viewer's
tests.
