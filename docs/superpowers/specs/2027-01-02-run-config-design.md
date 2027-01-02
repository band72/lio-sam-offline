# Run config: the settings of a run, by sensor

## Why
A map should carry a readable record of how it was made, to repeat it, certify it and tune each sensor's settings. Today
the settings survive only as one long line in `slam-log.csv` and the audit trail.

## What
- The viewer's right panel gets a **Config** tab between Topics and Logs: Landmarks, Topics, Config, Logs.
  - A map with a SLAM log (a run just made, or an opened map folder that has one): the settings it was made with.
  - Otherwise: the current settings, for the next run.
- `RUN-Config.md` in the map folder, written by `process` after the map, and by the viewer each time it saves a map that
  has a SLAM log. Written to a `.part` file, then renamed; a failure never stops the map being saved.
- The report: the run (recording, made, version), then one table per sensor and stage: **Lidar**, **IMU**, **GPS**,
  **Features and mapping**, **Loop closure**, **Output**. Columns: setting, value, unit, what it does, and "changed" where
  the value is not LIO-SAM's default. GPS off is one line, "Not used". The two rotations are shown as matrices and as
  roll, pitch and yaw in degrees.

## Approaches
1. **Rebuild the settings from the SLAM log's settings line** (chosen). Every map made since the SLAM log has it; no new
   file to keep in step. Costs a parse of `key: value; …`, done by the existing settings reader.
2. Save `params.yaml` in each map folder. A second copy of the same facts, and older maps would still have none.
3. Report only in the viewer. The user asked for a file in the map folder too.

## Constraints
C++17; a plugin under `plugins/report-config/`; US English; tests first.

## Left to the builder
Wording of the meanings, number formatting (up to 6 significant digits), the exact key for when the tab redraws.
