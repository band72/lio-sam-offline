# TODO: lio-sam-offline

Goal: one ROS-free Linux command that turns a recorded bag into a repeatable survey map.

## Target platform (decided 2026-12)

**Linux only.** Windows and macOS are out of scope.

| | |
|---|---|
| OS | Ubuntu 24.04 LTS x86_64 |
| Toolchain | GCC 13, CMake ≥ 3.24, C++17 |
| Libraries | Ubuntu packages: `libgtsam-dev` (4.2), `libpcl-dev` (1.14), `libopencv-dev`, `libeigen3-dev` |
| CI runner | `ubuntu-24.04` |

- Stay on **GTSAM 4.2** to match LIO-SAM-V2. GTSAM 4.3 is a separate, later task.
- No ROS 2 at runtime. ROS 2 is needed only to record the LIO-SAM-V2 baseline in Phase 1.

## Phase 1: Baseline
The campus sample bag (408 s; `/points_raw`, `/imu_correct`, `/gps/fix`) is **Velodyne** data: its points have `ring` (uint16) and `time` fields. LIO-SAM-V2 never reads the `sensor:` setting and always assumes Ouster, so it cannot read this bag correctly as is.

- [ ] In a separate working copy of LIO-SAM-V2 (not `upstream/`), make it honour `sensor:`; ideally send that fix upstream
- [ ] Run it several times on the campus bag with the same config. Save the trajectory, keyframe poses and map point count from each run
- [ ] Measure the run-to-run spread. LIO-SAM-V2 is not repeatable, so this spread sets the regression tolerance
- [ ] Do the same for the Ouster sample bags once they are located

## Phase 2: Skeleton
- [x] CMake project with `liblio_sam`, `lio-sam-offline` and tests, linking GTSAM, PCL, OpenCV and Eigen from the start
- [x] Request OpenMP explicitly (LIO-SAM-V2 never does)
- [ ] CI on `ubuntu-24.04`: build and test, warnings as errors, `clang-format`
- [x] YAML config loader that accepts the existing `params*.yaml` files. It must honour `sensor:`, and report unknown keys
- [x] Bag reader for ROS 2 `.mcap` first, with no ROS dependency
- [ ] `docs/architecture.md`: map each ROS topic between the nodes to a direct call, and define the processing order
- [x] Viewer plugin (`plugins/viewer/`): import a bag, open and export PCD/PLY maps

## Phase 3: Core (`src/`), no loop closure yet
- [ ] Split `utility.hpp`: its non-inline functions and globals fail to link once all stages share one library
- [ ] Replace custom messages with plain structs, and TF2 with Eigen
- [x] `ImageProjection` (Velodyne and Ouster) and `FeatureExtraction`; checked against upstream's code on 999 campus scans (Velodyne)
- [x] `MapOptimization`, without loop closure; from the same state, each step matches upstream's code to about 0.001 mm (200 campus scans; worst 5 mm, on a scan that does not converge). Over many scans tiny rounding differences grow to centimetres, so compare whole runs by trajectory error, not point by point
- [ ] `ImuPreintegration`
- [ ] Move the function-local `static` state into class members, so two runs in one process are independent
- [x] Replace the `std::vector<bool>` match flags, which parallel loops write to (a data race), with `std::vector<uint8_t>`
- [ ] Drive everything from bag time in one fixed order; process every scan, including the last two that LIO-SAM-V2 leaves queued
- [ ] Write the map and trajectory as PCD with `std::filesystem`. Never delete an existing output folder
- [ ] CLI: `process`, with progress output and non-zero exit codes on failure
- [ ] Unit tests per stage
- [ ] Viewer: enable Run, with progress, a growing map and Cancel

**Milestone:** the campus bag produces a PCD map that is identical on every run.

## Phase 4: Loop closure and validation
- [ ] Trigger loop closure by bag time or keyframe count, not a wall-clock thread
- [ ] Regression against the baseline: trajectory error (ATE and RPE) within the Phase 1 spread, plus path length and loop gap. Expect small differences, because LIO-SAM-V2 can drop scans
- [ ] Determinism: identical maps across runs, including with different `numberOfCores`
- [ ] Performance: faster than real time on the sample bags on a typical laptop

## Phase 5: Survey output
Reuse the Python scripts in `upstream/scripts/` first; port them to C++ only if there is a reason to.

- [ ] Save sensor calibration (Ouster clock offset, IMU-to-lidar rotation) in the run folder; `densify` needs it to read the raw bag
- [ ] Georeferencing: fit the finished map to GNSS (from `georeference_map.py`)
- [ ] Writers: LAS/LAZ (PLY is done), including in the viewer
- [ ] Dense map builder (from `densify_map.py`)
- [ ] CLI: `export` and `densify`
- [ ] More inputs: ROS 1 `.bag`, ROS 2 sqlite3, and the Ouster + MicroStrain adapter (from `convert_ros1_bag.py`)

## Later
- [ ] Packaging: `.deb` and/or AppImage
- [ ] GPS factor inside the optimizer. It needs a NavSatFix-to-local conversion, which LIO-SAM-V2 leaves to an external node that it does not launch
- [ ] Surveyed landmarks from a CSV file
- [ ] `THIRD_PARTY_NOTICES.md` (GTSAM BSD, PCL BSD, OpenCV Apache-2.0, Eigen MPL2, PROJ MIT, LASzip Apache-2.0, Qt LGPL if used)
- [ ] User guide and a migration note for LIO-SAM-V2 users

## Out of scope
- Windows and macOS
- Live mapping and sensor recording
- Automatic target detection (`targetDetector`). It publishes a target's position relative to the sensor, but the optimizer uses it as the vehicle's absolute position in the map, which distorts the map. It needs a redesign, not a port
