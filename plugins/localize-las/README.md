# Localize a LAS or LAZ file

Turns, shifts and if asked scales the points of any LAS or LAZ file onto given coordinates, and writes a new LAS file with
everything else kept. How to use it: [docs/guide/localize.md](../../docs/guide/localize.md#a-las-or-laz-file).

| File | Purpose |
|---|---|
| [localize_las](localize_las.hpp) | `localizeLas()`: reads the points of both lists, solves with [localize](../localize/), and rewrites the file |

Command line only for now. The design: [2027-01-01-localize-las-design.md](../../docs/superpowers/specs/2027-01-01-localize-las-design.md).
