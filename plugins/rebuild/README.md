# Rebuild

Asks how to thin the points when a map is made again from its recording along the corrected path. The work itself is
[rebuildMap()](../../src/include/lio_sam_offline/rebuild.hpp) in the library.

- Each scan goes where [scans.csv](../../docs/guide/files.md#the-map-folder) and the keyframes, as they are now, put it. What
  corrections changed between two keyframes is spread over the scans between them, as when the path is exported by scan.
- Within a scan, the gyroscope gives the rotation, as in mapping, and the path gives the speed.
- Thinning keeps measured points, never averages: per cube, the one measured from closest by. The table of cubes covers the
  whole map, so places passed twice are not denser.
- All points count as surfaces of the keyframe before their scan, so the result can be edited, adjusted and rebuilt like any map.

How to use it: [docs/guide/editing.md](../../docs/guide/editing.md#rebuild-from-the-recording).
Tests: [test_rebuild.cpp](../../tests/test_rebuild.cpp) and the viewer's tests.
