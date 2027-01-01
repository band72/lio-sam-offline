# IMU angles: verify the extrinsic rotations as LIO-SAM's picture does

## Why
LIO-SAM's README checks the mounting with one picture: the lidar's axes with Roll+, Pitch+ and Yaw+, beside the IMU's axes
with its own Roll+, Pitch+ and Yaw+. Its example (IMU turned over under the lidar: x back, z down) has `extrinsicRot:
[-1, 0, 0, 0, 1, 0, 0, 0, -1]` and `extrinsicRPY: [0, 1, 0, -1, 0, 0, 0, 0, 1]`: for that IMU (MicroStrain 3DM-GX5-25) the
orientation uses other axes than the acceleration, so one matrix is not the transpose of the other. The program showed the
attitude only as dashed arrows, and IMU visual always set it to the transpose.

## What the user gets
A click on the car on the IMU page opens **Angles and directions** (plugin `plugins/imu-angles`):
- Left: the lidar, its x, y, z (red) and curved Roll+, Pitch+, Yaw+ (blue) about them.
- Right: the IMU, its x, y, z (green) placed by `extrinsicRot` (what it measures), and its curved Roll+, Pitch+, Yaw+
  (yellow) about the axes of `extrinsicRPY` (its attitude). Drag turns both views together; double-click goes back.
- Under them, in words: "IMU x points back; y left; z down" and "IMU roll+ is lidar pitch+; pitch+ is lidar roll−; yaw+ is
  lidar yaw+". An axis that is not square to the lidar is said with its directions.
- It follows the two rows on the page as they are typed; the rows are what the settings file holds.
- **Check with the recording…** opens IMU visual.
- On the IMU page: **LIO-SAM example** fills both rows with the example above.
- IMU visual keeps the IMU's own offset between the two rows (`extrinsicRPY` × `extrinsicRot`) when they differed on the
  page (it cannot measure it), and says so; when they agreed, that is the transpose. Turn 90° on the page keeps it too.
- The values are those of LIO-SAM's ROS 2 `params.yaml`, whose convention this program follows (ROS 1 inverts `extrinsicRPY`).

## Approaches
- **A new window on the click (chosen):** what was asked; the page's picture stays small.
- Draw roll, pitch and yaw on the page's picture: too crowded at that size.

## Builder's calls
- The words come from a function in the plugin (`anglesInWords`), tested on its own and against the LIO-SAM example.
- The views reuse the projection of the imu-vision picture (same eye, drag and double-click).
