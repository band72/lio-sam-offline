# Measure

Distances and areas on the map as seen from above, and distances in 3D, in the map's unit: meters or US survey feet. In the viewer: **Tools → Measure in 2D** and
**Measure in 3D**.

| File | Purpose |
|---|---|
| [measure](measure.hpp) | Lengths, areas, azimuths, their text, and the table to copy. No Qt or VTK |
| [measure_overlay](measure_overlay.hpp) | Draws lines and labels over the map. VTK |
| [measure_panel](measure_panel.hpp) | The panel, and the measurements made with it. Qt |
| [measure_window](measure_window.cpp) | Joins these to the viewer's window: mouse, keys, and when the tool ends |

How to use it: [docs/guide/viewer.md](../../docs/guide/viewer.md#measuring).

## How it behaves
- **2D and 3D:** a measurement with one height per place was made in 3D; one without, from above. Each tool draws only its own.
- **Units:** everything is in meters in the map's own frame until it becomes text. The tool's unit is not the map's: it starts as that,
  and changing it changes nothing else.
- **Snapping** is in [plugins/snap](../snap/). The places of the unfinished measurement come before it, so that a path can end and an
  area can close.
- **When the map changes** (Adjust, path edits, Undo, another map) the measurements are removed, because they would no longer fit it.

Tests: [test_measure.cpp](../../tests/test_measure.cpp) and `measuresFromAbove`, `measuresIn3d`, `overlaySaysHowLong`,
`overlayDraws3dAtItsHeights` in the viewer's tests.
