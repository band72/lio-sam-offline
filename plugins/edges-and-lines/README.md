# Edges and lines

Draws the lines of a PLY file over the open map or cloud: **Tools → Edges and lines…**, or File → Open map file while a map is
open. With Snap on, Measure takes the ends of the lines. See [the viewer guide](../../docs/guide/viewer.md).

| File | Holds |
|---|---|
| [edges](edges.hpp) | Reading a PLY with `element edge`, ascii or binary, with full coordinates. No Qt |
| [edges_window.cpp](edges_window.cpp) | Drawing them in the main window, and their ends for Measure |
