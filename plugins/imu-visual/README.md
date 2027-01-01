# IMU visual

What the IMU measured in a recording, shown on the vehicle, and the IMU's rotation solved from it: for an IMU mounted in
another orientation than the lidar. Opened by a click on the car on the IMU page of the viewer's settings.

| File | Purpose |
|---|---|
| [imu_solve](imu_solve.hpp) | Reads the IMU topic, finds standing still and pulling away, and solves `extrinsicRot` and `extrinsicRPY`. Library code |
| [imu_visual_dialog](imu_visual_dialog.hpp) | The window: the car with arrows for acceleration and turning, a plot over time, the result. Viewer code |

How to use it: [docs/guide/sensors.md](../../docs/guide/sensors.md#solve-it-from-a-recording-imu-visual).

## How it solves
- Standing still, the accelerometer reads gravity: its mean direction over the earliest calm second (little spread in any
  direction, no turning) that has a push after it is **up**.
- Pulling away adds a push across gravity: its mean over the first second that holds more than 0.3 m/s² (smoothed over
  0.15 s) is **forward**. Noise alone does not count.
- The rows of `extrinsicRot` are forward, left (up × forward) and up in the IMU's axes, so `extrinsicRot` × a reading at rest
  is (0, 0, g). `extrinsicRPY` is its transpose, as in [imu-vision](../imu-vision/README.md#which-way-round).
- When both directions are within 10° of an axis, rounding to right angles is offered.
- Acceleration in g is multiplied by the page's gravity first.

The result is the IMU against the vehicle; it is the IMU against the lidar if the lidar's x faces forward and z up.

Tests: `ImuVisual.*` in [tests/test_imu_visual.cpp](../../tests/test_imu_visual.cpp), and `carClickOpensButDragDoesNot` and
`solvesTheImuFromTheRecording` in the viewer's tests.
