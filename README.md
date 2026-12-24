# lio-sam-offline

**ROS-free offline LIO-SAM: one executable that turns a recorded bag into a survey map.**

A refactor of [LIO-SAM-V2](https://github.com/band72/LIO-SAM-V2) for post-processing. Its four SLAM nodes
(IMU preintegration, image projection, feature extraction, map optimization) become one library driven by a
single offline program for **Linux**. It reads recorded bags directly and writes maps, with no
ROS 2, DDS or RViz at runtime.

> **Status: early development.** It builds maps from ROS 2 `.mcap` bags and corrects drift where the
> survey returns to a place (loop closure). The viewer can also correct drift with landmarks.
> LAS export and georeferencing are still to come.
> See [TODO.md](TODO.md).

## Target usage

```text
lio-sam-offline process  survey.bag  --config params_ouster64.yaml  --out maps/run1/
lio-sam-offline export   maps/run1/  --las --georef gnss --epsg auto
lio-sam-offline densify  maps/run1/  survey.bag  --voxel 0.02
```

There is also an optional [desktop viewer](plugins/viewer/) built on the same library.

## Design

```
bag reader (ROS 2 / ROS 1)  →  time-ordered IMU + lidar stream
        →  liblio_sam: ImuPreintegration · ImageProjection · FeatureExtraction · MapOptimization
           (plain C++ classes, direct calls instead of ROS topics, deterministic and faster than real time)
        →  map + trajectory  →  PCD / PLY / LAS (georeferenced)
```

- Runtime dependencies: **GTSAM 4.2, PCL, OpenCV, Eigen**, and a bag reader. No ROS.
- Visualization: the optional viewer (Qt 5 and VTK), or export to CloudCompare or similar.
- Deterministic: the same bag and config should always produce the same map, unlike real-time playback.

## Repository layout

| Path | Purpose |
|---|---|
| `upstream/` | Git submodule → `LIO-SAM-V2` (`ros2` branch). Reference for the algorithms; **not modified here**. |
| `src/` | `liblio_sam`: SLAM core refactored out of the ROS nodes |
| `apps/` | `lio-sam-offline` command-line tool |
| `plugins/viewer/` | Optional desktop viewer: build maps, open, correct drift with landmarks, export |
| `python/` | Ported processing tools: bag conversion, LAS export, georeferencing, densify |
| `tests/` | Regression tests against LIO-SAM-V2 results on sample bags |
| `docs/` | Architecture notes, user guide |

## Getting the source

```bash
git clone --recurse-submodules https://github.com/band72/lio-sam-offline.git
```

## Building

```bash
sudo apt install build-essential cmake libgtsam-dev libpcl-dev libopencv-dev libeigen3-dev \
                 libyaml-cpp-dev liblz4-dev libzstd-dev libgtest-dev pkg-config \
                 libmetis-dev libtbb-dev libsuitesparse-dev
[ -e /usr/lib/x86_64-linux-gnu/libCppUnitLite.a ] || sudo ar rcs /usr/lib/x86_64-linux-gnu/libCppUnitLite.a   # see below
cmake -S . -B build && cmake --build build -j4
ctest --test-dir build
build/lio-sam-offline info BAG --config PARAMS.yaml                   # summarize a bag
build/lio-sam-offline process BAG --config PARAMS.yaml --out FOLDER   # build a map
build/plugins/viewer/lio-sam-viewer FOLDER                            # view, adjust, export
```

Ubuntu's `libgtsam-dev` refers to `libCppUnitLite.a`, a test library this project does not use, but does not include it,
and CMake then refuses to use GTSAM. The `ar` line creates an empty one.

The first configure downloads the MCAP library.

LIO-SAM-V2's `params*.yaml` files work as they are, but some set `surroundingkeyframeAddingDistThreshold: 0.1`.
Use `1.0`: on the campus sample it was as accurate, about twice as fast, and gave a map seven times smaller.

## Platform

Ubuntu 24.04 LTS (x86_64), built with GCC and CMake against Ubuntu's own GTSAM 4.2, PCL, OpenCV and Eigen
packages. Windows and macOS are out of scope. Details: [TODO.md](TODO.md#target-platform-decided-2026-12).

## License and attribution

Based on **LIO-SAM** by Tixiao Shan et al. (IROS 2020), which is licensed under **BSD 3-Clause**
(© 2020 Tixiao Shan, © 2021 Christoph Gruber), and on LeGO-LOAM (BSD 3-Clause, © 2018 Robust Field Autonomy
Lab). Code derived from either stays under BSD 3-Clause; see [licenses/](licenses/). New code written for this
project is MIT (see [LICENSE](LICENSE)). Full details, the paper citations and BibTeX are in
[NOTICE.md](NOTICE.md).

If you use this project, please cite: T. Shan et al., "LIO-SAM: Tightly-coupled Lidar Inertial Odometry via
Smoothing and Mapping," IROS 2020, pp. 5135–5142,
[doi:10.1109/IROS45743.2020.9341176](https://doi.org/10.1109/IROS45743.2020.9341176).
