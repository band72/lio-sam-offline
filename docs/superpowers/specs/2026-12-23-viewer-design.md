# Viewer design

**Purpose:** load a survey, run it, look at the map and save it without using a terminal. RViz-like, but with no ROS.

**What it does**
- **Import:** choose a bag and a config; show the bag summary and its GPS track.
- **Run:** build the map, showing progress and the growing map. Stop ends early and keeps the map so far. The result is saved only on request.
- **Open:** load a map folder (`GlobalMap.pcd` plus `transformations.pcd`) or a single PCD/PLY file.
- **Export:** save the map as PCD or PLY. LAS follows with the rest of the survey output.
- 3D view with rotate, pan and zoom; layers for map, path and GPS; colour by height or intensity.

**Rules**
- Lives in `plugins/viewer/` as a separate program. The library and command line build and work without it.
- The viewer holds no processing logic: opening, exporting and summarizing are `liblio_sam` functions.
- Files load in the background so the window stays responsive. A failed load leaves the current map in place.
- GPS is drawn over a map only after fitting it to the path by time (heading and offset only). It is a visual check, not georeferencing.

**Approaches considered**
- **Qt 5 + VTK (chosen):** Ubuntu packages, handles multi-million-point clouds, standard desktop controls.
- **PCL's built-in viewer window:** quicker to start, but has no real buttons, panels or dialogs.
- **RViz:** rejected, because it brings ROS back.

**Not included:** editing or measuring point clouds, live sensor display.
