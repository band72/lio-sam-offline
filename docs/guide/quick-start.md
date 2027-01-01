# Quick start

[Guide](README.md) · Before: [Install](install.md) · Next: [Recordings](recordings.md)

From a recording to a map in five steps. For a whole survey job, with control points and report, see the
[step-by-step guide](step-by-step.md).

## What you need
A ROS 1 or ROS 2 recording (`.bag`, `.db3` or `.mcap`; see [Recordings](recordings.md)) with:

- **Lidar scans** from a [supported sensor](sensors.md).
- **IMU data**, 200 samples a second or more if possible.
- **GPS fixes**, if you have them. They do not affect how the map is built, but can [place it on Earth](georeference.md) afterward.

**When recording:** keep the scanner still for the first few seconds, avoid sudden turns, and return to places you have
already been. Returning lets the program find and correct drift.

## In the viewer
1. Start **LIO-SAM Viewer** from the desktop.
2. **Import bag…** Choose the recording, or any part of a split one, then the lidar that recorded it, one of your own sensor models, or the settings you last used. The left panel shows how many lidar scans, IMU
   samples and GPS fixes there are.
3. **Settings → IMU…**: check how the IMU is mounted. A wrong mounting is the most common reason for a bad
   map. See [Sensors](sensors.md#how-the-imu-is-mounted).
4. **Run.** The map grows as it is built. **Stop** ends early and keeps the map so far. The bottom of the window shows the
   recording time in seconds and nanoseconds.
5. **Save map**, at the right end of the menu bar. Until then the map is only in memory.

Then correct drift with [control points](control-points.md), [edit the path](editing.md), [georeference](georeference.md) it, write a [survey report](report.md), or [export](files.md#export).

## On the command line

```bash
lio-sam-offline sensors                                           # list the models
lio-sam-offline info survey.mcap --sensor ouster/os64             # check the recording
lio-sam-offline process survey.mcap --sensor ouster/os64 --out maps/run1
lio-sam-viewer maps/run1
```

## Is the map good?
- Walls should be thin and straight, not doubled.
- Where the path returns to a place, both visits should line up.
- The GPS line should follow the path. It is moved and turned to fit, so compare its shape, not its position.

If not, see [Troubleshooting](troubleshooting.md#the-map-is-wrong).
