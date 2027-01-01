# IMU visual: solve the IMU's rotation from the recording

## Why
Setting `extrinsicRot` and `extrinsicRPY` means working out, by hand, how the IMU's axes lie against the lidar's, usually
from a photo and a diagram. A mistake shows only as a bad map. The recording already says how the IMU is mounted:
standing still, the accelerometer reads gravity, so *up*; pulling away, it reads the push, so *forward*. IMU visual shows
that and solves the rotation from it, so the numbers come from the data, not from guessing.

## What the user gets
On Settings → IMU, a click on the car picture (not a drag; a double-click still resets the view) opens **IMU visual**
(plugin `plugins/imu-visual`):

- The car, larger, with the IMU's axes as solved and an arrow for the acceleration measured at the slider's time.
- A time slider over the first 2 minutes of the recording's IMU topic, with play, and a plot of x, y and z acceleration
  under it. The slider moves the arrow.
- Two stretches, found by themselves and shaded on the plot: **still** (the calmest second: gives up) and
  **pulling away** (the first clear push forward after it: gives forward). Choose *Mark still* or *Mark pulling away* and
  drag on the plot to set one by hand.
- The result in words ("x forward, y left, z up") and as the two matrices, with how far each direction strays in its
  stretch ("up ±0.4°, forward ±3°"). **Round to right angles** (on when both directions are within 10° of an axis) shows
  the nearest axis-aligned rotation and how far the measurement is from it.
- **Copy** (both rows, as the settings file writes them), **Use these** (fills both rows on the IMU page, which redraws
  its picture), **Close**.
- Without an imported recording, or without IMU messages, or with no push found, it says so and what to do.

## Rules
- The solution is the IMU against the vehicle. It is the IMU against the lidar only if the lidar's x is forward and z up,
  which the IMU page's picture already assumes; the window says so in one line.
- `extrinsicRot` rows are forward, left, up in the IMU's axes (so `extrinsicRot` × a reading at rest = (0, 0, g)).
  `extrinsicRPY` is its transpose, as [the imu-vision notes](../../../plugins/imu-vision/README.md) explain.
- Acceleration in g (the page's checkbox) is multiplied by the page's gravity before use.
- Pulling away is taken as forward. Braking first gives the wrong sign; the words and the picture show it.

## Approaches
- **From the recording (chosen):** always there when a recording is imported, and the exact data mapping will use.
- **From a live IMU:** tilt the sensor by hand; needs it connected, and the recorder only speaks to Ouster.
- **Photo and questions ("which way does the IMU's x point?"):** what the turn buttons already do; no proof from data.

## Builder's calls
- The solving is plain code in the library (`imu_solve.hpp`) with its own tests; the window is viewer code.
- The IMU topic is read in the window's own thread with a wait cursor; reading stops after 2 minutes of IMU time.
- The acceleration arrow is added to the imu-vision picture as an optional extra arrow, so both windows draw one car.
- The Settings dialog is told the recording's path by the main window (`setRecording`).
