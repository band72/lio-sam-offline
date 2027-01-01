# Recordings

[Guide](README.md) · Before: [Quick start](quick-start.md) · Next: [Sensors](sensors.md)

ROS is not needed to read any of these.

| Format | Recorded by | Compressed |
|---|---|---|
| `.mcap` | ROS 2; the default since Iron (2023) | Yes, also as `.mcap.zstd` |
| `.db3` | ROS 2; the default up to Humble | By message, or as `.db3.zstd` |
| `.bag` | ROS 1, format 2.0 (since 2010) | BZ2 and LZ4 |

What counts is what is in the file, not its name. Nothing is ever written to a recording.

## Recording an Ouster
The viewer records an Ouster lidar and its built-in IMU itself, without ROS.

1. Connect the scanner by network cable and give this computer an address in the scanner's network. For a scanner at 192.168.1.50,
   that is for example 192.168.1.10.
2. **File → Record from Ouster…** It searches the network and connects. If it finds nothing, type the scanner's address.
3. Choose the **settings for the map**: the usual ones are for outdoors, the others for small rooms. They change nothing in the recording.
4. Click **Start recording**. If the scanner sends its data to another computer, you are asked whether to change that. It lasts until
   the scanner loses power.
5. Keep the scanner still for 3 seconds, with **nobody moving close to it**: the map begins with what it sees then. In a small room,
   something large moving nearby at the start left the path 8 cm off to the end. After that, move slowly.
6. Click **Stop recording**, then **Open recording**. **Run** builds the map.

- **Nothing arrives?** On Windows, the firewall asks about the program at the first recording: choose **Allow**, also for public
  networks. That needs an administrator. On Linux, allow the UDP ports that the message names.
- **Disk space:** about 4 MB a second for 64 channels at 1024 x 10. Recording ends by itself when the disk is nearly full.
- **If the power fails,** the file can still be read up to the last second or so.
- **Time:** scans and IMU data are moved to this computer's time together. That is not exact enough to combine them with GPS in motion.
- **Only the `LEGACY` data format is supported.** Older scanners have no other, and it is the usual one up to firmware 2.x.

Tested with an OS1-64 (firmware 2.4.0) standing still. The map does not grow while recording. For a computer without a screen there is a
[Python recorder](../../plugins/recorder/README.md).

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
