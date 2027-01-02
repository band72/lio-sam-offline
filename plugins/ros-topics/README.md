# ROS topics

What a data file holds, and where it disagrees with the settings, in one file: `ROSTOPICS.md`. It shows the custom
settings an import needs before a long run, not after.

- **Command line:** `lio-sam-offline topics FILE [--sensor MODEL | --config PARAMS.yaml] --out FOLDER` writes
  `FOLDER/ROSTOPICS.md`. The settings are taken as given, so a topic they name that is not in the file shows up.
- **Viewer:** the **Topics** tab on the right shows it for the imported recording and the settings, updated when they
  change, or for an opened LAS, LAZ, PLY or PCD file, or the ROSTOPICS.md of an opened map folder.
- **Map folders:** `process`, and **Save map** in the viewer for a map made from a recording, write one beside the map, for
  that recording and the settings the map was made with. Writing it never stops the map being saved.

For a recording (`.bag`, `.mcap`, `.db3`, or a folder of one):

- Every topic, with its type, messages and rate over the whole recording; an IMU's rate over the span of its own first readings,
  so one that starts a moment late is not taken to be slow. Up to 2 % under 200 Hz counts as 200 Hz.
- The first scan of each lidar topic: rows by columns and fields (of a PointCloud2), rings, and how long one scan takes. Raw
  scanner packets are named as such.
- The first 50 readings of each IMU topic: whether it has an orientation (not if the driver says it has none, or leaves the
  identity in place), and whether it reads in m/s² or in g.
- With settings, **Conflicts with the settings**, each with what to set: a topic that is not in the file, more than one
  lidar or IMU topic, an IMU under 200 Hz (and, if no topic in the file is that fast, that the IMU must be recorded faster), N_SCAN or Horizon_SCAN unlike the scans, the wrong make, orientation and g
  settings unlike the readings. "None found." if there are none.

For a file without topics, its header:

| File | What it says |
|---|---|
| `.las`, `.laz` | Version, point format, compressed or not, points (the 64-bit count of LAS 1.4 too), scale, offset, bounds, coordinate system, units, made by |
| `.ply` | Text or binary, each element with its count and properties, comments |
| `.pcd` | Its header lines: fields, sizes, types, width, height, points, data |
| `.pcap` | Packets, time span, and the packets to each UDP port with the make they belong to (Ouster 7502 and 7503, Velodyne 2368 and 8308). The program cannot make a map from a pcap. A pcapng file is named, not read |

| File | Purpose |
|---|---|
| [ros_topics](ros_topics.hpp) | Reading each kind of file, the conflicts, and writing `ROSTOPICS.md` |
| [topics_tab](topics_tab.cpp) | The viewer's Topics tab |

Tests: `RosTopics*` in [tests/test_ros_topics.cpp](../../tests/test_ros_topics.cpp) and `savingWritesRosTopics` and
`rightPanelHasLandmarksTopicsAndLogs` in the viewer's tests.
