# Sensors

[Guide](README.md) · Before: [Recordings](recordings.md) · Next: [Settings](settings.md)

## Supported models

| Make | Models | Name on the command line | Driver |
|---|---|---|---|
| Velodyne | VLP-16, VLP-32C, HDL-32E, VLS-128 | `velodyne/vlp16`, `vlp32c`, `hdl32e`, `vls128` | `velodyne_driver` |
| Ouster | 32, 64 or 128 channels; 64 also for small rooms or with an external IMU | `ouster/os32`, `os64`, `os128`, `os64-indoor`, `os64-external-imu` | `ouster-ros` |
| Livox | Mid-360, Avia, HAP | `livox/mid360`, `avia`, `hap` | `livox_ros_driver2` |
| RIEGL | not supported | | proprietary: [why](../../plugins/sensors/riegl/README.md) |

> **How far each is tested.** Two real recordings in motion have been checked: one from a VLP-16, and one from a driven
> Ouster with a separate IMU. An OS1-64 has been checked standing still,
> [recorded without ROS](recordings.md#recording-an-ouster). Livox is tested only with made-up data in its driver's format. Try a short recording first, and please report what you find.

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
columns; for 512 or 2048, change **Points per ring**. Scans need the `ring` and `t` fields. For 64 channels in a small room, use
`os64-indoor`: with the outdoor settings, a sensor standing still seemed to move.

**Ouster with an external IMU.** `os64-external-imu` reads `/points_raw` and `/imu_correct`, as
[lio-sam-ros2](https://github.com/band72/lio-sam-ros2) records them: the IMU already turned into the lidar's axes, with its
orientation. A raw IMU topic, such as `/imu/data` or `/ekf/imu/data`, needs its mounting set in **Settings → IMU…** first.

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
| `extrinsicTrans` | Where the IMU is, measured from the lidar's origin along the lidar's axes, in meters |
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

### See it in the viewer
**Settings → IMU…** draws the lidar and the IMU on a car or a person with a backpack, and redraws them as you type:

![The IMU tab of the settings: the numbers at the left, and at the right a car with the IMU and its axes](../images/imu-mounting.png)

- The thick arrows are the IMU's axes according to `extrinsicRot`: x red, y green, z blue. The line below says the same in words.
  Compare them with the axes printed on your IMU.
- The front of the vehicle is the lidar's x axis. Drag to look from another side; double-click to go back; click for
  [Angles and directions](#check-the-angles-and-directions).
- **Turn 90° about the IMU's x, y or z** changes both matrices, so you need not work them out.
- Dashed arrows appear if `extrinsicRPY` says something else than `extrinsicRot`. For most IMUs that is a mistake, and **Match the
  attitude to the rotation** corrects it.
- A matrix that cannot be a rotation, or that mirrors the IMU, is pointed out.

Sizes and the distance between lidar and IMU are not to scale. The picture shows what the numbers say; it cannot know how the IMU is
really mounted, so also do the check above.

### Check the angles and directions
**Click the car** (without dragging) to open **Angles and directions**, drawn as in LIO-SAM's README: the lidar with its axes
and its Roll+, Pitch+ and Yaw+ at the left, the IMU at the right.

- The IMU's green axes are where it measures acceleration and turning: **IMU rotation to lidar** (`extrinsicRot`).
- Its yellow Roll+, Pitch+ and Yaw+ turn about the axes of the orientation it reports: **IMU attitude rotation** (`extrinsicRPY`).
- Under the picture, in words: for example "IMU x points back; y left; z down" and "IMU roll+ is lidar pitch+; pitch+ is lidar
  roll−; yaw+ is lidar yaw+". Compare them with the labels on your IMU. The window follows the two rows as you type.
- The two rotations differ for IMUs that report their orientation in other axes than their acceleration. **LIO-SAM
  example: IMU turned over under the lidar (x back, z down)**, under the picture on the IMU page, fills in the values from
  LIO-SAM's `params.yaml` for its MicroStrain 3DM-GX5-25: `extrinsicRot: [-1, 0, 0, 0, 1, 0, 0, 0, -1]`, `extrinsicRPY: [0, 1,
  0, -1, 0, 0, 0, 0, 1]`. LIO-SAM's README says the x axes point the same way, but its picture and these numbers both have
  the IMU's x back and its z down.
- This program reads `extrinsicRPY` as LIO-SAM's ROS 2 version does. LIO-SAM's ROS 1 version inverts it, so its `params.yaml`
  writes the same mounting as `[0, -1, 0, 1, 0, 0, 0, 0, 1]`: an `extrinsicRPY` from a ROS 1 file must be transposed (rows
  written as columns) before use here.
- **Check with the recording…** opens IMU visual, below.

Both rows are in the settings file, as in LIO-SAM's `params.yaml`: **Save** on the settings writes it, and the command line
reads it with `--config PARAMS.yaml`.

### Solve it from a recording: IMU visual
**Check with the recording…** in Angles and directions opens **IMU visual**. It reads the first 2 minutes of the imported recording's IMU and shows
what the IMU measured, so the rotation comes from the data, not from a photo. Before a survey, a short setup recording is enough:
stand still for two seconds, then drive off, and turn once.

- The white arrow is the acceleration and the yellow arrow the turning, drawn from the IMU in the lidar's axes. The yellow ring shows
  which way it turns. Move the slider, or **Play**, and watch them follow what the vehicle did: standing still, white points up;
  pulling away, it leans forward; turning left, yellow points up.
- The plot shows the IMU's own x, y and z over time. The blue stretch is where it stood still (which gives up), the green where it
  pulled away (which gives forward). Both are found by themselves; to set one by hand, choose **still** or **pulling away** and
  drag on the plot.
- The result is said in words and as both matrices. **Round to right angles** gives the nearest square mounting and how far the
  measurement is from it. **Arrows in the lidar's axes by the rotation on the IMU page** checks the numbers already there.
- **Copy** puts both rotations on the clipboard as the settings file writes them; **Use these** puts them on the IMU page. If the
  attitude row on the page differs from the rotation on purpose, as for the 3DM-GX5-25, the IMU's own offset between the two
  (`extrinsicRPY` × `extrinsicRot`) is kept: the recording cannot measure it. **Turn 90°** on the IMU page keeps it too.

Pulling away is taken as forward, so do not start by reversing or braking. This is the IMU against the vehicle, which is the IMU
against the lidar if the lidar's x faces forward and its z up.

## Adding a model or make
See [plugins/sensors/README.md](../../plugins/sensors/README.md).
