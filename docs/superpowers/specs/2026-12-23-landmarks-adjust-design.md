# Landmarks and Adjust: design

**Purpose:** correct the drift of a finished map using landmarks, then export the trajectory and landmarks. Hand-editing the path (move, rotate, delete a stretch) comes later.

**What it does**
- **Landmarks:** click a map point and name it. Surveyed coordinates are optional and can be typed or imported from CSV (`name,x,y,z`).
- Clicking the same name again records another sighting. When drift has drawn an object twice, marking both copies tells Adjust they are one object.
- **Adjust:** moves the path so landmarks meet their surveyed coordinates and repeated sightings meet each other. It spreads the correction along the path, rebuilds the map and lists each landmark's error before and after. **Reset** returns to the map as opened.
- **Export trajectory:** CSV of time, x, y, z, roll, pitch, yaw.
- **Export landmarks:** CSV of name, map position, surveyed position and error.
- **Save map folder:** always a new or empty folder; the original is never changed.

**Rules**
- Adjust needs two located landmarks with surveyed coordinates more than 1 m apart horizontally, or one landmark seen twice. Three or more surveyed landmarks are recommended: with two, a mistyped coordinate cannot be noticed.
- Surveyed coordinates may be large (UTM). The map stores 32-bit positions, so an adjusted map is kept relative to a saved origin. Trajectory and landmark CSVs contain full coordinates.
- Errors are shown only when they mean something: a map that has not been adjusted is not in survey coordinates.
- All logic is in `liblio_sam`; the viewer only calls it.
- Maps saved before this feature still open, but cannot take landmarks. They must be processed again.

**Approaches considered**
- **Re-solve the path as a pose graph (chosen):** the recorded motion between keyframes is kept as measurements and landmarks are added. Spreads the correction by how much each step can be trusted. GTSAM is already used.
- **Stretch the path between landmarks by interpolation:** simpler, but ignores rotation, so walls bend.
- **Re-run the mapping with landmarks inside:** could also repair bad matches, but takes minutes per try. Possible later.

**Not included:** removing sudden tracking jumps, detecting targets automatically, coordinate system conversion.
