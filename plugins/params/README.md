# Params

Ready-made sets of tuning values for the mapping: the **Preset** list at the top of the viewer's settings.

| File | Purpose |
|---|---|
| [presets](presets.hpp) | The presets, and which settings each one changes |

They come from the three files in [lio-sam-ros2/config](https://github.com/band72/lio-sam-ros2/tree/ros2/config):
`params_survey_grade.yaml`, `params_med_accuracy_slow.yaml` and `params_med_accuracy_fast.yaml`.

- A preset sets only the ten values in which those files differ. The lidar model, IMU noise and IMU mounting in them belong to one
  scanner, so they are left as imported.
- **Farthest point** is never set beyond the range of the imported sensor.

What each one does, with measured results: [docs/guide/settings.md](../../docs/guide/settings.md#presets).

To add one, add a line in [presets.cpp](presets.cpp) and in the guide.

Test: `presetsFillInOnlyTheTuning` in the viewer's tests.
