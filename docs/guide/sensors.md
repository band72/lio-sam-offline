# Sensors

[Guide](README.md) · Before: [Quick start](quick-start.md) · Next: [Settings](settings.md)

## Supported models

| Make | Models | Name on the command line | Driver |
|---|---|---|---|
| Velodyne | VLP-16, VLP-32C, HDL-32E, VLS-128 | `velodyne/vlp16`, `vlp32c`, `hdl32e`, `vls128` | `velodyne_driver` |
| Ouster | 32, 64 or 128 channels | `ouster/os32`, `os64`, `os128` | `ouster-ros` |
| Livox | Mid-360, Avia, HAP | `livox/mid360`, `avia`, `hap` | `livox_ros_driver2` |
| RIEGL | none yet | | [why, and what is needed](../../plugins/sensors/riegl/README.md) |

> **How far each is tested.** Only the VLP-16 has been checked on a real recording. Ouster and Livox are tested with
> made-up data in their drivers' formats. Try a short recording first, and please report what you find.

Each model's settings are in [plugins/sensors/](../../plugins/sensors/). They are a starting point: they suit outdoor surveys
and cannot know how your IMU is mounted.

## Choosing a model
- **Viewer:** **Import bag…** asks which lidar made the recording. Choose **Other: use a settings file…** for your own file.
- **Command line:** `--sensor livox/mid360`, or `--config my.yaml`.

With a model, the topic names are found for you when the recording has just one lidar or one IMU topic. Otherwise set them in
[your own settings file](settings.md#your-own-settings-file).

## Notes for each make

**Velodyne.** Has no IMU suitable for mapping, so you need a separate one. Enter its mounting and noise.

**Ouster.** Uses the built-in IMU. Its mounting is filled in for the driver's usual `os_lidar` frame. The models expect 1024
columns; for 512 or 2048, change **Points per ring**. Scans need the `ring` and `t` fields.

**Livox.** Both of the driver's message formats work: its own `CustomMsg`, and `PointCloud2`. The built-in IMU reports in g,
which the settings allow for.
- **HAP:** the IMU's position is not known, so it is set to 0. Measure it.
- **Horizon:** start from Avia, and replace the IMU position with the one in Horizon's manual.

## IMUs that do not measure orientation
Many IMUs, including those in Ouster and Livox scanners, measure only acceleration and turning. Turn off **IMU measures
orientation** (`imuHasOrientation: false`). Roll and pitch then come from gravity and the gyroscope, and the map's heading
starts at 0.

**Keep the scanner still for the first second or more.** At the start, movement cannot be told apart from gravity, and the
map may begin tilted.

## How the IMU is mounted
Three settings say how the IMU sits relative to the lidar:

| Setting | Meaning |
|---|---|
| `extrinsicTrans` | Where the IMU is, measured from the lidar's origin along the lidar's axes, in metres |
| `extrinsicRot` | Turns a direction measured by the IMU into the lidar's axes: 9 numbers, row by row |
| `extrinsicRPY` | The same for the IMU's own orientation. For most IMUs it is `extrinsicRot` with rows and columns swapped. Not used when `imuHasOrientation` is false |

If both have their axes pointing the same way, both rotations are `1, 0, 0, 0, 1, 0, 0, 0, 1`.

Example: seen from above, the IMU is turned 90° to the left on the lidar, so the IMU's x axis points along the lidar's y axis:

```yaml
extrinsicRot: [0.0, -1.0, 0.0,   1.0, 0.0, 0.0,   0.0, 0.0, 1.0]
extrinsicRPY: [0.0, 1.0, 0.0,   -1.0, 0.0, 0.0,   0.0, 0.0, 1.0]
```

**Check it:** with the scanner level and still, the IMU's acceleration turned by `extrinsicRot` should be about
`0, 0, +9.8`.

## Adding a model or make
See [plugins/sensors/README.md](../../plugins/sensors/README.md).
