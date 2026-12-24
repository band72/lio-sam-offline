# Viewer

Desktop window for LIO-SAM maps. RViz-like, with no ROS.

```bash
sudo apt install qtbase5-dev libvtk9-qt-dev     # then build the project as usual
build/plugins/viewer/lio-sam-viewer [MAP]       # MAP: a map folder, or a .pcd/.ply file
```

- **Import bag:** choose a `.mcap` recording and its `params*.yaml`; shows a summary and the GPS track.
- **Open map:** a map folder (`GlobalMap.pcd`, `transformations.pcd`) or a single PCD/PLY file.
- **Export:** save the open map as PLY or PCD.
- **Run:** disabled until the mapping algorithm is ported.

Mouse: left drag rotates, middle drag (or Shift + left) pans, wheel zooms.

GPS is shown over a map only when the bag and map overlap in time. It is turned and shifted to fit the path,
so use it as a visual check, not as georeferencing.

The viewer is optional: it is skipped if Qt 5 or VTK is missing, or with `-DLIO_SAM_BUILD_VIEWER=OFF`.
