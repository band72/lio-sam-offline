# ROS topics: what a data file holds, beside the settings

## Why

Settings that do not fit the recording are found late: after an import fails, or after a long run makes a poor map.
On 2027-01-01 three were found that way: an IMU topic the bag did not have, an IMU at only 20 Hz, and Horizon_SCAN 512
where the scans were 1024 wide. One file that says what a data file holds, and where it disagrees with the settings,
shows the custom settings an import needs before the run.

## What

A plugin, `plugins/ros-topics`, writes `ROSTOPICS.md`:

- `lio-sam-offline topics FILE [--sensor MODEL | --config PARAMS.yaml] --out FOLDER` writes `FOLDER/ROSTOPICS.md` for any
  file the program opens. Without settings it has no conflicts section.
- `process` writes one into the map folder, for the recording and the settings it used.
- The viewer writes one into the map folder when it saves a map made from a recording.
- Writing it never stops the map being saved: a failure is a note.

For a recording (`.bag`, `.mcap`, `.db3`, or a folder of one):

- The files, the time span, and a table of every topic: type, messages, rate.
- The first scan of each lidar topic: rows by columns, fields, rings, and how long one scan takes.
- The first readings of each IMU topic: whether it has an orientation, and whether it reads in m/s² or in g.
- "Conflicts with the settings", each with what to set:
  - a lidar, IMU or GNSS topic the settings name that the file lacks, with those it has
  - more than one lidar or IMU topic to choose from
  - an IMU at under 200 Hz, with the faster ones, or that the IMU must be recorded at 200 Hz or more
  - N_SCAN or Horizon_SCAN unlike the scan
  - a sensor type whose fields the scan lacks (Livox or not)
  - imuHasOrientation true where the IMU has none; imuAccelerationInG unlike the readings
  - "None found" when there are none

For a file without topics, its header, and that settings do not apply to it:

- LAS or LAZ: version, point format, compressed or not, points, scale, offset, bounds, coordinate system, software.
- PLY: text or binary, each element with its count and properties, comments.
- PCD: version, fields, sizes, types, width, height, points, data.
- pcap: time span, packets, and the packets to each UDP port, with the make those ports belong to
  (Ouster 7502 and 7503, Velodyne 2368 and 8308). The program cannot map a pcap; the file says so.
  pcapng is named, not read.

## Not

- No window in the viewer for now. One can show the same text later.
- It does not change the settings. It says what to set.

## Approaches

- **One report writer in the core library, used by the command line and the viewer** (chosen): one place for the text,
  testable without Qt, and `process` needs it anyway.
- A viewer-only window: leaves the command line and map folders without it, which is where runs are kept.
- A Python script: outside the program, so the viewer and `process` could not write it.

## Left to the builder

The wording of each line, how many IMU readings to look at, and the layout of the Markdown.
