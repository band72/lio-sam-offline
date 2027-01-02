# lio-sam-offline

![The viewer building a map of a campus: trees and buildings colored by height, with the path in orange](docs/images/viewer.png)

**Turns a recorded lidar and IMU survey into a 3D map, on Linux, without ROS.**

Build the map in a desktop viewer or on the command line, correct it with control points or by hand, and export it. Based on
[LIO-SAM](https://github.com/TixiaoShan/LIO-SAM), rebuilt for processing recordings: the same recording and settings always give
the same map.

> **Early development.** Checked on two real recordings, from a Velodyne VLP-16 and from a driven Ouster with a separate IMU, and on an Ouster
> OS1-64 standing still.
> Livox support is tested only with made-up data. What is planned: [TODO.md](TODO.md).

## Start here

On Ubuntu 24.04, [install the libraries](docs/guide/install.md#1-install-the-libraries), then:

```bash
git clone https://github.com/band72/lio-sam-offline.git
cd lio-sam-offline
./install-local.sh        # no root needed; puts LIO-SAM Viewer on your desktop
```

Open **LIO-SAM Viewer**, choose **Import bag…**, pick your recording (`.mcap`, `.db3` or `.bag`) and lidar, then **Run**.

## New since version 0.4.0

- **Localize a LAS or LAZ file** from any maker into a new LAS file, keeping every point, in the viewer or on the command line:
  [how](docs/guide/localize.md#a-las-or-laz-file).
- **Best fit map** is the new name of the last step, which shifts and turns the whole map onto control without bending it:
  [how](docs/guide/control-points.md#5-best-fit-map-the-last-step). The command is still `move-to-control`.
- **Settings** is a menu with one line for each group, and the Landmarks buttons are in pairs.
- **Units come from the data** and everything follows them: a rosbag is in meters until survey control or a coordinate system
  in US survey feet makes it a feet map; a LAS file keeps its own. [How](docs/guide/georeference.md#units).
- **US English** throughout. Maps and settings saved earlier still open. Version 0.4.0 and earlier cannot read a map saved with
  its units written as `meters`.
- **Help pages** corrected.
- **Config tab and `RUN-Config.md`**: every setting of a run, by sensor, marking what is not LIO-SAM's default, kept in each
  map folder and shown beside Topics and Logs: [how](plugins/report-config/README.md).
- **Color themes**: Theme-1 rainbow elevation, Theme-2 grayscale intensity and Theme-3 elevation shaded by intensity, in
  **Color by**: [what they show](plugins/color-themes/README.md).

## Milestones

| | Milestone | Guide |
|---|---|---|
| ✅ | **Survey-grade editable trajectory** (most important): move, turn or delete parts of the path, adjust it to control points, spread the misclosure, and last use **Best fit map** to put the whole map on control | [Editing](docs/guide/editing.md) · [Control points](docs/guide/control-points.md) · [Misclosure](docs/guide/settings.md#spreading-the-misclosure) |
| ✅ | **Localize** (the very last step): turn, shift and if asked scale the finished map so that two or more points, 2D, 3D or height only, get the coordinates they must have. Also for any maker's LAS or LAZ file | [Localize](docs/guide/localize.md) |
| ✅ | **Trajectory survey grade support**: compare the path with post-processed GNSS/INS and correct it to that, estimated accuracy, graphs; SBET, RTKLIB, NMEA, CSV, TUM in, and SBET, CSV, DXF, KML, GeoJSON, TUM out | [Trajectory](docs/guide/trajectory.md) |
| ✅ | **Survey report**: errors at control and check points, and where along the path they occur, ASPRS accuracy statements, landmarks used, misclosure, [method of adjustment](docs/guide/methodology.md) | [Survey report](docs/guide/report.md) |
| ✅ | **View LAS and LAZ files**: look at and measure finished clouds, such as aerial surveys, in their own unit | [The viewer](docs/guide/viewer.md#las-and-laz-files) |
| ✅ | **Check any vendor's LAS or LAZ**: accuracy at surveyed points, by ASPRS 2024 and NSSDA | [Checking automatically](docs/guide/certifying-map.md#a-las-or-laz-from-another-maker) |
| ✅ | **Certify a part of a site**: an area of interest, outlined with dots in the viewer and the report | [Certifying a part](docs/guide/certifying-map.md#certifying-a-part-of-a-site) |
| ✅ | **Export slices**: only chosen elevations, or all but those | [Files and export](docs/guide/files.md) |
| ✅ | **IMU mounting picture**: see how the IMU sits on a car or backpack while you set its rotation | [Sensors](docs/guide/sensors.md#see-it-in-the-viewer) |
| ✅ | **ROS 1 and ROS 2 recordings**: `.bag`, `.db3` and `.mcap`, whole or split | [Recordings](docs/guide/recordings.md) |
| ✅ | **Cross-platform support**: Linux and Windows, as three separate projects | The next three rows |
| ✅ | **lio-sam-offline** (this one): Linux, Ubuntu 24.04. Needs no ROS or ROS 2 | [Install](docs/guide/install.md) |
| ✅ | **lio-sam-win**: the same programs for Windows 10 and 11. Needs no ROS, ROS 2 or WSL | [lio-sam-win](https://github.com/band72/lio-sam-win) |
| ✅ | **lio-sam-wsl**: LIO-SAM Studio, a different program, for Windows 11 through WSL2. Uses ROS 2 Jazzy, which comes with it | [lio-sam-wsl](https://github.com/band72/lio-sam-wsl) |
| ✅ | **SLAM warnings, clean map, survey steps**: where mapping had trouble, the vehicle and moving things removed, and what to do next | [The viewer](docs/guide/viewer.md#slam-warnings) |
| ✅ | **GPS while mapping** (not yet tried on a real recording) and **merging two drives** (tried only on one drive split in two) | [Settings](docs/guide/settings.md#gps-while-mapping) · [Command line](docs/guide/command-line.md#merging-two-drives) |

✅ done. The full list is in [TODO.md](TODO.md).

## Guide

| Getting a map | Improving it | Reference |
|---|---|---|
| **[Step-by-step guide](docs/guide/step-by-step.md)** · **[Example project](docs/guide/example-project.md)** | | |
| [Install](docs/guide/install.md) | [The viewer: 2D and 3D](docs/guide/viewer.md) | [All settings](docs/guide/settings.md) |
| [Quick start](docs/guide/quick-start.md) | [Editing the path](docs/guide/editing.md) | [Command line](docs/guide/command-line.md) |
| [Recordings](docs/guide/recordings.md) · [Sensors](docs/guide/sensors.md) | [Control points](docs/guide/control-points.md) · [Localize](docs/guide/localize.md) | [Files and export](docs/guide/files.md) |
| [Troubleshooting](docs/guide/troubleshooting.md) | [Georeferencing and LAS](docs/guide/georeference.md) | [Development](docs/guide/development.md) |
| | [Survey report](docs/guide/report.md) | [Trajectory and its formats](docs/guide/trajectory.md) |

## Submittals for Board review

The recommended minimum for a Board to review a 3D map: control and check points, 3D edges and lines, imagery, the adjusted
trajectory as its own file, and the report behind them. The program makes most of these (edges and lines only for walls,
corners and poles), and **not the imagery**. Vendors using other software can follow the
[specification](docs/submittal-specification.md).

1. [The list](docs/guide/submittals.md)
2. [Making each file](docs/guide/submittals-files.md)
3. [How a submittal is checked](docs/guide/submittals-review.md)
4. [Checking a folder of submittals automatically](docs/guide/certifying-map.md)

## What it does

| | |
|---|---|
| **Reads** | [ROS 1 and ROS 2 recordings](docs/guide/recordings.md) (`.bag`, `.db3`, `.mcap`; also split or compressed) from Velodyne, Ouster and Livox. RIEGL is proprietary and [will not be supported](plugins/sensors/riegl/README.md) |
| **Maps** | Combines lidar and IMU, and corrects drift where the path returns to a place |
| **Corrects** | Adjusts the map to surveyed control points, and recommends where to add more or which to check. Corrects the path to a better trajectory |
| **Places** | Puts the map in any of some 5,000 coordinate systems with GPS, in meters or US survey feet |
| **Reports** | A printable survey report with the errors at control and check points |
| **Edits** | Moves, turns, smooths or deletes parts of the path in 2D or 3D, with Undo |
| **Localizes** | A finished map, or any LAS or LAZ file, onto given coordinates |
| **Writes** | LAS, PLY and PCD maps; the path as CSV, SBET, DXF, KML, GeoJSON or TUM; landmarks as CSV |

## License and attribution

Based on **LIO-SAM** by Tixiao Shan et al. (IROS 2020), which is licensed under **BSD 3-Clause**
(© 2020 Tixiao Shan, © 2021 Christoph Gruber), and on LeGO-LOAM (BSD 3-Clause, © 2018 Robust Field Autonomy
Lab). Code derived from either stays under BSD 3-Clause; see [licenses/](licenses/). New code written for this
project is MIT (see [LICENSE](LICENSE)). Full details, the paper citations and BibTeX are in
[NOTICE.md](NOTICE.md).

If you use this project, please cite: T. Shan et al., "LIO-SAM: Tightly-coupled Lidar Inertial Odometry via
Smoothing and Mapping," IROS 2020, pp. 5135–5142,
[doi:10.1109/IROS45743.2020.9341176](https://doi.org/10.1109/IROS45743.2020.9341176).
