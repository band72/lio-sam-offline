# Development

[Guide](README.md)

## Layout

| Path | Purpose |
|---|---|
| [src/](../../src/) | `liblio_sam`: reading, mapping, adjusting and editing. No ROS |
| [apps/](../../apps/) | The command line |
| [plugins/viewer/](../../plugins/viewer/) | The desktop viewer |
| [plugins/sensors/](../../plugins/sensors/) | Readers and settings for each make of lidar |
| [plugins/georeference/](../../plugins/georeference/) | Coordinate systems, units and GPS |
| [plugins/trajectory/](../../plugins/trajectory/) | Trajectory files, comparing and correcting |
| [plugins/shift/](../../plugins/shift/) | How a correction moved the path, as colored lines |
| [plugins/localize-las/](../../plugins/localize-las/) | Localizing a LAS or LAZ file into a new one |
| [plugins/measure/](../../plugins/measure/) | Measuring distances and areas from above, and distances in 3D |
| [plugins/rebuild/](../../plugins/rebuild/) | Asks how to thin the points when rebuilding a map from its recording |
| [plugins/snap/](../../plugins/snap/) | Finding building corners and the center of round things near a click |
| [plugins/recorder/](../../plugins/recorder/) | Records an Ouster without ROS: in the viewer, and as a Python program of its own |
| [plugins/params/](../../plugins/params/) | Presets for tuning the mapping |
| [tests/](../../tests/) | Unit tests and the campus regression check |
| [docs/superpowers/](../superpowers/) | Design documents and plans |
| `upstream/` | Submodule with LIO-SAM-V2, for reference only. Fetch it with `git submodule update --init` |

## How it works

```text
bag reader  →  scans and IMU samples in recorded order                 src/bag_*.cpp, one for each format
  sensor reader        points with ring and time                      plugins/sensors/
  ImageProjection      removes the scanner's movement within a scan
  FeatureExtraction    finds edges and surfaces
  MapOptimization      matches them with the map; closes loops
  ImuPreintegration    predicts the next position
→  map and path  →  Adjust, edit, export
```

These are plain classes called one after another, not nodes, so results are repeatable. How loop closure differs from
LIO-SAM-V2: [src/README.md](../../src/README.md#loop-closure).

## Test

```bash
cmake -S . -B build && cmake --build build -j4
ctest --test-dir build -j4 --output-on-failure
```

Run the [campus check](../../tests/README.md#campus-regression-check) before merging anything that can change a map. CI cannot,
because the recording is too large.

## Format

```bash
git ls-files '*.cpp' '*.hpp' | xargs clang-format-18 -i
```

What is planned: [TODO.md](../../TODO.md).
