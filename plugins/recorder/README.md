# Recorder

Records an **Ouster** lidar and its built-in IMU, without ROS, on Linux and Windows. There are two ways:

- **In the viewer:** **File → Record from Ouster…** See the [guide](../../docs/guide/recordings.md#recording-an-ouster). Nothing else is
  needed, and it writes `.mcap`.
- **`ouster_record.py`,** for a computer without a screen. Needs Python and writes `.bag`. The rest of this page is about it.

From the same data, both write the same points and IMU values, to the last digit (120 scans of an OS1-64).

## Set up
1. Connect the sensor to this computer by network cable, and give the computer an address in the sensor's network.
2. In this folder:

   ```bash
   python -m venv python
   python/bin/pip install -r requirements.txt              # Linux
   python\Scripts\pip install -r requirements.txt          # Windows
   ```

## Record
Use that folder's Python: `python/bin/python` on Linux, `python\Scripts\python` on Windows.

```bash
python ouster_record.py os1-991900000000.local walk.bag --send-here
```

- The sensor is found by its address, or by `os-` or `os1-`, its serial number and `.local`.
- **Ctrl+C** ends the recording. Or give `--seconds 60`.
- **`--send-here`** tells the sensor to send to this computer, if it does not do so yet. It is not saved in the sensor: after a power cut it sends to
  the old address again. Whatever received its data before gets nothing until then. Without the option, nothing in the sensor is changed.
- Keep the sensor still for the first 3 seconds, then move slowly.
- **Nobody should move close to the sensor at the start.** The map begins with what it sees then. In a small room, something large moving nearby
  in the first 3 seconds left the path 8 cm off to the end.

Then import the file as **Ouster, 64 channels** (or 32, 128). There is also one for 64 channels in a small room.

## Good to know
- **Disk space:** 8.3 MB a second for 64 channels at 1024 x 10 while recording, in `walk.bag.raw`. The bag is written from that at the end, so for a
  moment both are there.
- **It says so** if nothing arrives within 3 seconds, or if data was lost.
- **Firewall:** the computer must let Python receive from the network.
- **Time:** the sensor counts from when it was switched on, unless it is given a clock. The recorder moves scans and IMU data together to this
  computer's time. That is not exact enough to combine it with GPS in motion.
- **Only the `LEGACY` data format,** the only one of older sensors and the usual one up to firmware 2.x.

## Tested
With an OS1-64 (firmware 2.4.0, 1024 x 10) on Windows 11, standing still: no data lost, and walls upright against the IMU's gravity. The tests use a
made-up sensor with known points:

```bash
python -m unittest discover plugins/recorder
```

They are not part of `ctest`. Not tried yet: other models and modes, Linux, and a recording in motion.
