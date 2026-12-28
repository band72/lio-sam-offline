# Recordings

[Guide](README.md) · Before: [Quick start](quick-start.md) · Next: [Sensors](sensors.md)

ROS is not needed to read any of these.

| Format | Recorded by | Compressed |
|---|---|---|
| `.mcap` | ROS 2; the default since Iron (2023) | Yes, also as `.mcap.zstd` |
| `.db3` | ROS 2; the default up to Humble | By message, or as `.db3.zstd` |
| `.bag` | ROS 1, format 2.0 (since 2010) | BZ2 and LZ4 |

What counts is what is in the file, not its name. Nothing is ever written to a recording.

**To record an Ouster without ROS,** on Linux or Windows, use the [recorder](../../plugins/recorder/README.md).

## Recordings in several parts
Long recordings are often split into numbered files. Choose the folder **or any one of the parts**: all of them are read as one
recording. The left panel, and `lio-sam-offline info`, say how many files that is.

Files belong together if

- `metadata.yaml`, which ROS 2 writes into the folder, lists them; or
- their names differ only in number and date, such as `walk_0.bag` and `walk_1.bag`, and each starts within 2 seconds of where another
  ends.

Separate recordings in one folder are therefore not mixed. To map one part only, copy it to another folder.

If a folder has the same recording in several formats, `.mcap` is used first, then `.db3`, then `.bag`. Choose a file to decide yourself.

## What must be in it
- **Point clouds:** `sensor_msgs/PointCloud2`, or Livox's own `CustomMsg`, with a ring and a time for each point.
  Turn off any motion correction in the scanner's driver: mapping corrects each scan for turning and movement itself, and
  doing it twice displaces the points.
- **IMU data:** `sensor_msgs/Imu`.
- **GPS**, if you have it: `sensor_msgs/NavSatFix`.

Raw packets, such as `velodyne_msgs/VelodyneScan`, are not enough. Play them through the scanner's ROS driver and record the point
clouds it makes.

## If recording stopped suddenly
A `.bag.active` or `.mcap` file that was never finished, for example because the battery ran out, is read as far as it goes. Compare its
length with what you expect.
