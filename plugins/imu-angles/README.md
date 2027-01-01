# IMU angles

**Angles and directions**: the lidar's axes with Roll+, Pitch+ and Yaw+, beside the IMU's axes with its own, drawn from the
two rotations of the settings, as [LIO-SAM's README](https://github.com/TixiaoShan/LIO-SAM#prepare-imu-data) checks a
mounting. Opened by a click on the car on the IMU page of the viewer's settings.

| File | Purpose |
|---|---|
| [angles](angles.hpp) | The two rotations in words: where the IMU's axes point, and which lidar turn each of its turns is |
| [angles_window](angles_window.hpp) | The window and its two views. Viewer code |

- The IMU's axes are the columns of `extrinsicRot`; its roll, pitch and yaw turn about the rows of `extrinsicRPY`
  (see [imu-vision](../imu-vision/README.md#which-way-round)). Each turn is counter-clockwise seen from the tip of its axis.
- LIO-SAM's example, for a MicroStrain 3DM-GX5-25 turned over under the lidar (its x back, its z down): `extrinsicRot: [-1, 0, 0, 0, 1,
  0, 0, 0, -1]`, `extrinsicRPY: [0, 1, 0, -1, 0, 0, 0, 0, 1]`: "IMU x points back; y left; z down" and "IMU roll+ is lidar
  pitch+; pitch+ is lidar roll−; yaw+ is lidar yaw+". The IMU page has a button that fills these in.

This program reads `extrinsicRPY` as LIO-SAM's ROS 2 version does (`q * extRPY`); its ROS 1 version inverts it, so a ROS 1
`params.yaml` writes the transpose (`[0, -1, 0, 1, 0, 0, 0, 0, 1]` for the same example).

When the two rows differ, what stays fixed is the IMU's own offset between its attitude and acceleration axes,
`extrinsicRPY` × `extrinsicRot`: IMU visual's Use these and the page's Turn 90° keep it.

How to use it: [docs/guide/sensors.md](../../docs/guide/sensors.md#check-the-angles-and-directions).
Tests: `anglesInWordsFollowTheRotations` and `anglesWindowShowsTheLioSamExample` in the viewer's tests.
