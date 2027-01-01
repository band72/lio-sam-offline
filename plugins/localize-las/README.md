# Localize a LAS or LAZ file

Turns, shifts and if asked scales the points of any LAS or LAZ file onto given coordinates, and writes a new LAS file with
everything else kept. How to use it: [docs/guide/localize.md](../../docs/guide/localize.md#a-las-or-laz-file).

| File | Purpose |
|---|---|
| [localize_las](localize_las.hpp) | `localizeLas()`: reads the points of both lists, solves with [localize](../localize/), and rewrites the file |

| [localize_las_dialog](localize_las_dialog.hpp) | The viewer's dialog: the points to click and where they must be |
| [localize_las_window](localize_las_window.cpp) | The main window's part: the clicks in the map, and saving |

In the viewer: **Tools → Localize LAS or LAZ file…**. The design: [2027-01-01-localize-las-design.md](../../docs/superpowers/specs/2027-01-01-localize-las-design.md).
