# SLAM warnings

What went wrong, or nearly, while a recording was mapped. The mapping itself is not changed by recording it.

| Warning | What happened |
|---|---|
| IMU restarted | The IMU estimate became implausible, or could not be solved, and was started again |
| Too few features | A scan had too few edges or flat surfaces to be matched; its position is the IMU's guess |
| Weak geometry | The surroundings did not fix every direction, as on open ground or along a long wall |
| Scan skipped | A scan had no points, or no IMU data around it. Scans left out on purpose (`mappingProcessInterval`) are not listed |

Consecutive scans with the same warning are one stretch.

Every run keeps `slam-log.csv` in the map folder, also when there were no warnings. Maps made by earlier versions have no log; process the recording again.

- **Viewer:** Tools → SLAM warnings…. Double-click a warning to go there; stretches are orange on the path. **Export log…** saves CSV or HTML.
- **Command line:** `lio-sam-offline slam-log MAP --out warnings.csv` (or `.html`).
- The survey report states the count.
