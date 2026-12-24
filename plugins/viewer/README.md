# Viewer

Desktop window for LIO-SAM maps. RViz-like, with no ROS.

```bash
sudo apt install qtbase5-dev libvtk9-qt-dev     # then build the project as usual
build/plugins/viewer/lio-sam-viewer [MAP]       # MAP: a map folder, or a .pcd/.ply file
```

- **Import bag:** choose a `.mcap` recording and its `params*.yaml`; shows a summary and the GPS track.
- **Open map:** a map folder (`GlobalMap.pcd`, `transformations.pcd`) or a single PCD/PLY file.
- **Save map folder:** the map as shown, with its landmarks, in a new or empty folder.
- **Export:** the map (PLY or PCD), the trajectory (CSV) or the landmarks (CSV).
- **Run:** builds the map from the imported bag while you watch it grow. **Stop** ends early and keeps the map so far.
  The result is not on disk until you use **Save map folder**. It is the same map `lio-sam-offline process` makes.

## Correcting drift with landmarks

1. Click **Place landmark**, then click a point in the map. Give it a name and, if you have them, its surveyed
   coordinates. **Import CSV** loads many at once (`name,x,y,z`); place each one under the same name.
2. Click **Adjust map**. The path bends so that landmarks meet their surveyed coordinates, and the map follows.
   The table shows each landmark's error before and after. **Reset** goes back.
3. **Save map folder** and export. After Adjust, exported CSVs are in survey coordinates; map files are relative
   to the origin in the folder's `origin.csv`.

- Spread at least five landmarks along the path. Two or three are accepted, but can leave a long path no better.
- The error after adjusting is always small, because the map was fitted to those landmarks. To judge accuracy,
  leave a few surveyed points out and compare them yourself.
- If drift shows one object twice, place a landmark on both copies with the same name. This works without surveyed
  coordinates.
- Maps made before this feature cannot take landmarks. Process the bag again.

Mouse: left drag rotates, middle drag (or Shift + left) pans, wheel zooms.

GPS is shown over a map only when the bag and map overlap in time. It is turned and shifted to fit the path,
so use it as a visual check, not as georeferencing.

The viewer is optional: it is skipped if Qt 5 or VTK is missing, or with `-DLIO_SAM_BUILD_VIEWER=OFF`.
