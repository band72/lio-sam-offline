# Troubleshooting

[Guide](README.md) · Before: [Command line](command-line.md)

## The recording will not open

| Message | What to do |
|---|---|
| A topic is not in the recording | The message lists the topics there are. Set the right one under **Settings** or your settings file |
| Not sure which settings the recording needs | `lio-sam-offline topics BAG --config PARAMS.yaml --out FOLDER` lists its topics, rates and first scan, and what to change in [ROSTOPICS.md](../../plugins/ros-topics/README.md) |
| `holds separate recordings` | The folder has several recordings. Choose the file itself |
| `raw packets, which must be turned into point clouds first` | The scanner's driver was not running fully while recording. See [Recordings](recordings.md#what-must-be-in-it) |
| `the end is missing` | The file was copied only in part. Copy it again |
| `the recording is damaged` | Copy it again. If that does not help, `rosbag reindex` (ROS 1) or `ros2 bag reindex` may |
| `no room to decompress it` | A `.zstd` recording is unpacked in the temporary folder first. Free some space, or set `TMPDIR` to a larger disk |
| `this recording is not from a Livox`, or the reverse | Choose the right make |
| `point cloud has no … field` | The driver was not set to record a ring and a time for each point. Both are needed; change the driver's settings and record again |
| `the IMU data has no orientation` | Turn off **IMU measures orientation** |
| `the IMU seems to report acceleration in g` | Turn on **Acceleration is in g** |
| RIEGL scanners are not supported | See [why](../../plugins/sensors/riegl/README.md) |

## The map is wrong

| What you see | Likely cause |
|---|---|
| It flies apart or spins at once | Wrong [IMU mounting](sensors.md#how-the-imu-is-mounted): [look at it](sensors.md#see-it-in-the-viewer). Or wrong units |
| The whole map leans | The scanner moved in the first second, or `extrinsicRot` is slightly off |
| Walls smear in turns | Wrong `extrinsicRot`, or missing times for each point |
| Doubled walls where the path returns | Drift was not recognized. Raise **Search within**, [spread the misclosure](settings.md#spreading-the-misclosure) or [force the closure](settings.md#forcing-the-closure) if you ended where you started, or place the same [landmark](control-points.md) on both visits |
| It jumps to a wrong place | A false match. Lower **Largest mismatch** or **Search within** |
| It slides along a corridor or tunnel | Nothing there shows movement forward. Add control points |
| Long, slow bending | Normal drift. Add [control points](control-points.md) |

## The viewer

| What you see | What to do |
|---|---|
| **Run** or **Settings** is gray | Import a bag first |
| **Georeference…** is gray | The map needs a path, and a bag with GPS must be imported |
| "the GPS fixes are not from the same time as this map" | Import the bag this map was made from |
| "… is not in meters or US survey feet", "has no eastings" or "does not count east and north" | Choose another [coordinate system](georeference.md#units) from the list |
| Errors of hundreds of meters after Adjust | The control points were imported in the wrong units. Import them again |
| Heights are tens of meters off | GPS heights are [not above sea level](georeference.md#what-to-know-about-the-coordinates) |
| "their coordinates are in another system" | The control points are more than 1 km from the map. Import them again with the right coordinate system and units |
| **Adjust map** is gray | Place at least two landmarks with surveyed coordinates, or one landmark on two visits |
| "process the bag again to edit its path" | The map is a single file, or from an early version. Process the bag again |
| Slow with a large map | Turn on the height slice in 2D, or make a map with a larger keyframe spacing |
| The desktop icon asks for permission | Right-click it and choose **Allow Launching** |

## Building
- **CMake cannot use GTSAM, or mentions `CppUnitLite`:** run the `ar` line in [Install](install.md#1-install-the-libraries).
- **"Viewer: skipped":** install `qtbase5-dev` and `libvtk9-qt-dev`, then build again.
- **The build stops or the computer hangs:** too little memory. Use `-j2`.

## The error log
Every error the viewer showed, and every error that ended a command, is kept in `~/.local/state/lio-sam-offline/errors.csv`
(on Windows `%LOCALAPPDATA%\lio-sam-offline\errors.csv`) with the time, what was being done, and which map or recording. **Help → Error log…** lists them, newest first;
**Export log…** saves them as CSV or a web page. The last 2000 are kept. `LIO_SAM_ERROR_LOG` names another file.

## Still stuck?
[Open an issue](https://github.com/band72/lio-sam-offline/issues) with the full message, the exported error log, the
lidar and IMU models, and what `lio-sam-offline info` prints.
