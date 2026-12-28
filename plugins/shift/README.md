# Path shift

How a correction moved the path: a coloured line at each keyframe, a graph, and the movement played back. In the viewer:
**View → Path shift**.

| File | Purpose |
|---|---|
| [shift](shift.hpp) | How far each keyframe moved, the figures, where things are drawn, and the colours. No Qt or VTK |
| [shift_overlay](shift_overlay.hpp) | Draws it over the map. VTK |
| [shift_panel](shift_panel.hpp) | The panel with the controls and the graph. Qt |
| [shift_window](shift_window.cpp) | Joins these to the viewer's window: what is compared, and when it opens and closes |

How to use it: [docs/guide/viewer.md](../../docs/guide/viewer.md#path-shift).

Tests: [test_shift.cpp](../../tests/test_shift.cpp), and `showsHowAdjustMovedThePath` and `showsHowPlacingTurnedThePath` in the viewer's tests.
