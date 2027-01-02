# Report config

Every setting a SLAM run uses, grouped by sensor, so a map carries a readable record of how it was made: to repeat it,
certify it, or tune one sensor's settings.

## Where it shows

- **`RUN-Config.md`** in the map folder. `lio-sam-offline process` writes it after the map; the viewer writes it each time
  it saves a map that knows its settings, including an opened map saved again. If it cannot be written, the map is saved
  anyway, and the command line says `note: RUN-Config.md not written: …`.
- The viewer's **Config** tab, on the right between Topics and Logs:
  - for a map with a SLAM log, a run just made or an opened map folder: the settings it was made with;
  - otherwise: the current settings, those of the next run.

## What it holds

The run (recording, when it was made, the program's version), then a table for each of **Lidar**, **IMU**, **GPS**,
**Features and mapping**, **Loop closure** and **Output**: each setting, its value, unit, what it does, and *changed*
where the value is not LIO-SAM's default. With GPS off, the GPS section says "Not used". The two IMU rotations are shown
as matrices and as roll, pitch and yaw in degrees (roll about x, then pitch about y, then yaw about z).

## Where the settings come from

A map keeps its settings as one line in `slam-log.csv` (`# settings: …`), which every map made since the SLAM log has.
The report is rebuilt from that line, so older maps without a SLAM log get no `RUN-Config.md`, and their Config tab shows
the current settings. The log writes every comma and quote in that line as `;`; the reader puts them back.

## Code

- [report_config.hpp](report_config.hpp): `configFromSettingsLine`, `runConfigText`, `runConfigOfMap`, `writeRunConfig`
- [config_tab.cpp](config_tab.cpp): the viewer's tab
- Tests: [tests/test_report_config.cpp](../../tests/test_report_config.cpp), and in the viewer's tests
  `configTabShowsTheSettingsOfTheRun` and `savingWritesRosTopics`
