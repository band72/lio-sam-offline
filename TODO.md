# TODO: lio-sam-offline

Goal: one ROS-free Linux command that turns a recorded bag into a repeatable survey map.

## Target platform (decided 2026-12)

**Linux only.** Windows has its own projects: [lio-sam-win](https://github.com/band72/lio-sam-win), without ROS, and
[lio-sam-wsl](https://github.com/band72/lio-sam-wsl), with ROS 2 inside WSL2. macOS is out of scope.

| | |
|---|---|
| OS | Ubuntu 24.04 LTS x86_64 |
| Toolchain | GCC 13, CMake ≥ 3.24, C++17 |
| Libraries | Ubuntu packages: `libgtsam-dev` (4.2), `libpcl-dev` (1.14), `libopencv-dev`, `libeigen3-dev` |
| CI runner | `ubuntu-24.04` |

- Stay on **GTSAM 4.2** to match LIO-SAM-V2. GTSAM 4.3 is a separate, later task.
- No ROS 2 at runtime. ROS 2 is needed only to record the LIO-SAM-V2 baseline in Phase 1.

## Next (recommended 2026-12-31)
Test what is there on real data before adding features. In this order:

- [ ] Process the Ouster drive again with GPS inside SLAM turned on: the first real test of that and of the SLAM log. Compare with
      the map made without, above all where the drive comes back to the same place
- [ ] Record a small site as two separate, overlapping drives, with RTK GPS if there is one, and survey at least 20 check points that
      can be recognized in the scans (painted marks, building corners). This tests merging and gives a first real accuracy figure.
      The sample dataset cannot: its points come from the map itself
- [ ] Keep the box around the vehicle (`selfBox`) in the rig's settings file, so that it is not typed in before each cleaning
- [ ] Find the building corners still missed or inaccurate (9 of 29), then draw a plan of the walls

## Phase 1: Baseline
The campus sample bag (408 s; `/points_raw`, `/imu_correct`, `/gps/fix`) is **Velodyne** data: its points have `ring` (uint16) and `time` fields. LIO-SAM-V2 never reads the `sensor:` setting and always assumes Ouster, so it cannot read this bag correctly as is.

- [x] In a separate working copy of LIO-SAM-V2 (not `upstream/`), make it honor `sensor:`; ideally send that fix upstream
- [x] Run it several times on the campus bag with the same config. Save the trajectory, keyframe poses and map point count from each run
- [x] Measure the run-to-run spread. It is 7 to 15 m, too large to be a target, so GPS is used instead; see `tests/baseline/`
- [ ] Do the same for the Ouster sample bags once they are located

## Phase 2: Skeleton
- [x] CMake project with `liblio_sam`, `lio-sam-offline` and tests, linking GTSAM, PCL, OpenCV and Eigen from the start
- [x] Request OpenMP explicitly (LIO-SAM-V2 never does)
- [x] CI on `ubuntu-24.04`: build and test, warnings as errors, `clang-format`
- [x] YAML config loader that accepts the existing `params*.yaml` files. It must honor `sensor:`, and report unknown keys
- [x] Bag reader for ROS 2 `.mcap` first, with no ROS dependency
- [ ] `docs/architecture.md`: map each ROS topic between the nodes to a direct call, and define the processing order
- [x] Viewer plugin (`plugins/viewer/`): import a bag, open and export PCD/PLY maps

## Phase 3: Core (`src/`)
- [x] Split `utility.hpp`: its non-inline functions and globals fail to link once all stages share one library
- [x] Replace custom messages with plain structs, and TF2 with Eigen
- [x] `ImageProjection` (Velodyne and Ouster) and `FeatureExtraction`; checked against upstream's code on 999 campus scans (Velodyne)
- [x] `MapOptimization`; from the same state, each step matches upstream's code to about 0.001 mm (200 campus scans; worst 5 mm, on a scan that does not converge). Over many scans tiny rounding differences grow to centimeters, so compare whole runs by trajectory error, not point by point
- [x] `ImuPreintegration`
- [x] Move the function-local `static` state into class members, so two runs in one process are independent
- [x] Replace the `std::vector<bool>` match flags, which parallel loops write to (a data race), with `std::vector<uint8_t>`
- [x] Drive everything from bag time in one fixed order; process every scan, including the last two that LIO-SAM-V2 leaves queued
- [x] Write the map and trajectory as PCD with `std::filesystem`. Never delete an existing output folder
- [x] CLI: `process`, with progress output and non-zero exit codes on failure
- [x] Unit tests per stage
- [x] Viewer: Run, with progress, a growing map and Stop

**Milestone reached:** the campus bag produces a PCD map that is identical on every run, with 3 or 4 cores. It is 0.30 m from GPS (median), and takes 299 s for 408 s of data.

## Phase 4: Loop closure and validation
- [x] Loop closure, triggered by recording time instead of a wall-clock thread ([how it works](src/README.md#loop-closure))
- [ ] Try loop closure on a recording with large drift and several revisits; the campus bag has little of either
- [x] Automatic regression check on the campus bag: median GPS error below 0.35 m, and the same path as the last accepted result ([how to run it](tests/README.md#campus-regression-check))
- [x] Store its path again (`--accept`), on the machine that made the last one: since the start of the path is held firmly, rounding
      moves the path by up to 4 mm. So does another machine: elsewhere the version before was 4 mm off too, with the same GPS error
- [ ] Run that check in CI. It needs somewhere to host the 1.7 GB bag, or a self-hosted runner
- [x] Determinism: identical maps across runs, including with different `numberOfCores`
- [ ] Performance: faster than real time on a typical laptop. Reached on the 12-core workstation with 1 m keyframes; 0.1 m took 720 s, measured with other runs sharing the machine

## Landmarks and path editing
- [x] Landmarks: place, import, export; Adjust bends the path to them ([design](docs/superpowers/specs/2026-12-23-landmarks-adjust-design.md))
- [x] Export the trajectory as CSV
- [x] Trajectory suite (`plugins/trajectory/`): import SBET, RTKLIB, NMEA, CSV and TUM; compare, find the time offset, correct; graphs, table and checks; export SBET, DXF, KML, GeoJSON and TUM
- [ ] Try the correction with a real post-processed GNSS/INS trajectory and check points. So far: made-up drives with known truth, and the campus bag with its plain GPS
- [ ] Heights in other systems than the ellipsoid's, with geoid models
- [x] Edit the path by hand in 2D or 3D: move, rotate or delete a stretch, with Undo ([design](docs/superpowers/specs/2026-12-24-2d-3d-editing-design.md))
- [x] Recommend where control is missing and which point looks wrong
- [ ] Say so if there was no memory to look for a wrong point; at present it then looks as if there were none
- [x] Insert a node in the trajectory editor where a scan was taken ([guide](docs/guide/editing.md#edit-single-nodes))
- [x] Snap to nodes in the trajectory editor ([guide](docs/guide/viewer.md#snap))
- [x] Measure in 3D with snap: slope, horizontal distance and height difference ([guide](docs/guide/viewer.md#measuring-in-3d))
- [ ] Read an inserted node's scan from the recording, so that it has points of its own at once
- [x] `adjust` on the command line
- [x] Check points, and adjusting or running again with the same landmarks
- [x] Choose for each point whether it corrects horizontally, vertically or both ([guide](docs/guide/control-points.md#horizontal-vertical-or-both))
- [x] Survey report ([guide](docs/guide/report.md))
- [x] Errors at surveyed points along the path, before and after Adjust ([guide](docs/guide/report.md#trajectory-errors-at-surveyed-points))
- [x] Measure the misclosure after each run, and spread it along the path ([guide](docs/guide/settings.md#spreading-the-misclosure))
- [x] Translate and rotate to known control, as the last step, after editing and correcting errors: shifts and turns the finished
      map as a whole onto surveyed points, without bending the path again ([guide](docs/guide/control-points.md#5-best-fit-map-the-last-step))
- [x] Export only chosen elevations ([guide](docs/guide/files.md#only-some-elevations))
- [x] Menu bar, and a Help window with the whole guide and a [step-by-step guide](docs/guide/step-by-step.md)
- [x] First person view along the path ([guide](docs/guide/viewer.md#fpv-first-person-view))
- [x] Correct heights with grips in the height graph ([guide](docs/guide/trajectory.md#correct-the-heights))
- [x] Rebuild the points from the recording along the corrected path, with a choice of thinning; the report says how
      ([guide](docs/guide/editing.md#rebuild-from-the-recording))
- [x] Check a folder of submittals by ASPRS 2024 and NSSDA, with reports, deficiencies and 3D lines ([guide](docs/guide/certifying-map.md))
- [x] Certifying map: check a LAS or LAZ of any maker, without a map folder ([plugins/certifying-cloud/](plugins/certifying-cloud/README.md))
- [x] Certifying map: certify an approved area only ([plugins/approved-area/](plugins/approved-area/README.md))
- [ ] Certifying cloud: try it on a real survey with independent check points; vegetated accuracy
- [ ] Certifying map: check a submitted LAS or DXF against the map, and look for two walls' corner edge only once

### Findings for the next iteration (2026-12-30)
Found while writing the paper's sections on rebuilding and on editing by hand.

- [x] **Audit trail**, a record of its own beside the survey report, for a trial or state requirements ([guide](docs/guide/audit.md)): every
      step with date, version, who, where, how far and why; hashes of recording, control and map files; a chain of hashes; its own export
      and check. The report has only its fingerprint
- [x] The report says in every case that the path was edited by hand, and does not call a check point independent if it was there
- [x] Read what Florida, Georgia, North Carolina, Texas and Rules 902(13) and 902(14) ask of such a record. None names an audit trail. Closest: the
      Florida DOT handbook, 40.2 (July 2024; read section 40 of the newer one of February 2025)
- [ ] Have a lawyer or the board confirm that the signature file meets Rule 5J-17.062(4), F.A.C.
- [ ] A draft of the certification under Rules 902(13) and 902(14), for a lawyer to finish
- [ ] Job details: equipment, dates, who did the fieldwork and the processing. The survey report has no license number or business yet, which Rule
      5J-17.051(3)(c), F.A.C., asks for on survey maps and reports
- [x] Record exports too: which LAS file was handed over, with its hash
- [x] Signature file and page to sign, as in Rule 5J-17.062(4), F.A.C. ([guide](docs/guide/audit.md#sealing-files))
- [ ] A trusted time stamp or digital signature for the fingerprint, so that it need not be kept elsewhere by hand
- [ ] Rebuilding leaves the errors at check points as they were, because each sighting stays tied to its keyframe. The report now names
      the check points marked before. Offer to place them again in the rebuilt map
- [x] The path can be corrected after rebuilding: the report says so and suggests rebuilding again
- [ ] Thinning keeps the point measured from closest by, which makes surfaces look thicker: on the campus recording 29 mm at 0.05 m, against
      23 mm with every point. Try the point nearest to the middle of those in the cube
- [ ] Maps rebuilt before this was recorded have no "Points from" line in their report. They must be rebuilt once more

## Sensors
- [x] One folder per make with its reader and settings ([plugins/sensors/](plugins/sensors/))
- [x] Velodyne, Ouster and Livox; IMUs without orientation
- [x] Picture of the IMU's mounting in Settings ([plugins/imu-vision/](plugins/imu-vision/))
- [ ] Compare the IMU mounting with gravity in the imported recording
- [x] Record an Ouster without ROS, in the viewer or with Python ([plugins/recorder/](plugins/recorder/README.md))
- [ ] Check Ouster in motion, and Livox, on real recordings. So far an OS1-64 standing still: mounting right, indoors only with finer settings
- [ ] IMU position for Livox HAP and Horizon

## Phase 5: Survey output
Reuse the Python scripts in `upstream/scripts/` first; port them to C++ only if there is a reason to.

- [ ] Save sensor calibration (Ouster clock offset, IMU-to-lidar rotation) in the run folder; `densify` needs it to read the raw bag
- [x] Georeferencing: fit the finished map to GNSS ([guide](docs/guide/georeference.md))
- [ ] Heights above sea level, with a geoid model
- [ ] Choose between several GPS topics in the viewer
- [x] Write LAS 1.4, also in the viewer
- [x] Open LAS and LAZ files in the viewer, to look at and measure ([guide](docs/guide/viewer.md#las-and-laz-files))
- [ ] Faster opening of large LAZ files (one core now)
- [ ] Write LAZ
- [ ] Dense map builder (from `densify_map.py`)
- [x] CLI: `georeference`, `report` and `export`
- [ ] CLI: `densify`
- [x] ROS 1 `.bag` and ROS 2 `.db3`, compressed and split recordings ([guide](docs/guide/recordings.md))
- [ ] Check `.db3` and split recordings from a real recorder; so far only the campus recording converted
- [x] Refuse damaged files cleanly: PCD headers that cannot be true, message indices that point past their chunk (patched in the
      MCAP library), and impossible qualities, dates, rings and times. CI runs the unit tests with address and undefined behavior
      checks (`-DLIO_SAM_SANITIZE=ON`)
- [ ] Fuzz the readers again, LAS, LAZ and PLY above all. Leaks are not checked
- [ ] The Ouster + MicroStrain adapter (from `convert_ros1_bag.py`)
- [x] Every setting of a run by sensor: `RUN-Config.md` and the Config tab ([plugins/report-config/](plugins/report-config/README.md))
- [ ] `slam-log.csv` writes commas and quotes in its header as `;`. Report config reads it back; keep them in new logs
- [x] Color themes in Color by: rainbow elevation, grayscale intensity, shaded elevation ([plugins/color-themes/](plugins/color-themes/README.md))

## Later
- [x] Install for one user, with a desktop icon (`install-local.sh`)
- [ ] Packaging: `.deb` and/or AppImage
- [x] GPS factor inside the optimizer, off by default ([plugins/gps-slam/](plugins/gps-slam/README.md)). Not yet run on a real recording
- [ ] `THIRD_PARTY_NOTICES.md` (GTSAM BSD, PCL BSD, OpenCV Apache-2.0, Eigen MPL2, PROJ MIT, laz-perf Apache-2.0, Qt LGPL if used)
- [x] [User guide](docs/guide/README.md)
- [ ] Migration note for LIO-SAM-V2 users

## Out of scope
- RIEGL scanners and their `.rxp` and `.rdbx` files, which are proprietary ([why](plugins/sensors/riegl/README.md))
- Windows in this repository (see [Target platform](#target-platform-decided-2026-12)), and macOS
- Live mapping, and recording other makes than Ouster
- Automatic target detection (`targetDetector`). It publishes a target's position relative to the sensor, but the optimizer uses it as the vehicle's absolute position in the map, which distorts the map. It needs a redesign, not a port
