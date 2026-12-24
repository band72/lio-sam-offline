# IMU vision

Shows how the IMU sits on the lidar while its rotation is being set: a drawing on the IMU page of the viewer's settings.

| File | Purpose |
|---|---|
| [mounting](mounting.hpp) | What the matrices mean: directions in words, checks, and turning by 90° |
| [imu_view](imu_view.hpp) | The drawing and the buttons. Qt only, no OpenGL; part of the viewer |

How to use it: [docs/guide/sensors.md](../../docs/guide/sensors.md#see-it-in-the-viewer).

## Which way round
`toLidarFrame()` in [imu.cpp](../../src/imu.cpp) is what counts:

- acceleration in the lidar's axes = `extrinsicRot` × measured, so the **columns** of `extrinsicRot` are the IMU's axes;
- lidar attitude = measured attitude × `extrinsicRPY`, so the **rows** of `extrinsicRPY` are the axes of the attitude.

If both use the same axes, one matrix is the transpose of the other.

Tests: `imuMountingInWordsAndTurns` (also against `toLidarFrame()`) and `imuPictureFollowsTheNumbers` in the viewer's tests.
