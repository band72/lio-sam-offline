# Map units and the Settings menu

## Intent

A person working in US survey feet or in meters sees one unit everywhere: every dialog, panel, message, report and export of a
map. The unit comes from the data, so it cannot disagree with the survey it belongs to. Settings are reached from a menu, one
item per group.

## Goals

- One unit per open map, decided by its source, used by everything that shows, reads or writes a length.
- A **Settings** menu: Mapping, Units, Loop closure, Lidar, IMU, GPS, Limits.

## Not goals

- International feet (LAS files in that unit are still shown in meters, with the note they have today).
- Converting a map from one unit to another on request.
- Changing what is inside the program, a map folder or a settings file: all stay in meters.

## Which unit a map is in

The first line that applies:

| Source | Unit |
|---|---|
| An opened LAS or LAZ file | The file's own |
| Survey control read into the map | The unit of the control file, as stated when it is read |
| A coordinate system given to the map | That system's |
| A rosbag and nothing else | Meters |

- There is no free choice. The Units chooser on the left, the Units box in Settings and when georeferencing, and the
  Meters/Feet box of the Measure panel go away.
- A system in meters is not converted to feet, nor the reverse. For feet, choose the system's US survey feet version.
- Where a file or a local grid does not state its unit (control CSV, reference trajectory), the dialog that reads it keeps
  asking. That states what the file holds; it is the source.
- A map folder saved earlier opens in the unit it records, even if that was chosen by hand. Nothing is converted on opening.

## Settings menu

- The menu bar's **Settings…** item becomes a **Settings** menu with the seven items. Each opens the settings dialog on that
  page; the pages stay together in one dialog.
- **Units** shows the unit and why, for example "US survey feet, from the control points". It changes nothing.
- The menu is always there. Units works with no map or with any map. The other items need an imported rosbag, as Settings
  does today, and are grayed out without one.

## What follows the map's unit

- Settings fields: labels and values. 0.5 m reads as 1.640 ft; variances in ft². A field the person does not edit keeps its
  exact stored value.
- Edit path, node and landmark panels, height slice, vehicle box in Clean map, antenna fields in dialogs that belong to an
  open map, Measure, snap and area tools.
- Messages, notes, the audit trail (each entry states its unit; entries already written are left as they are).
- All reports: survey report, certifying-map, adjustment, trajectory check, SLAM log, Localize.
- Exports that follow the map today (LAS, PLY, PCD, CSV, DXF, lines and edges).

## What stays in meters

- Settings YAML files, map folder files, the audit of earlier entries.
- Formats defined in meters or degrees (SBET, TUM, KML, GeoJSON heights).
- Names of accuracy classes as the standards define them ("10 cm"); measured values beside them are in the map's unit.
- IMU noise figures, which are sensor data sheet values.

## Command line

- Output follows the same rule as the viewer.
- `--units` states the unit of an input file (control, source points, reference trajectory). It no longer converts results:
  where it would change a map's unit against its source, the command stops and says why.
- `--units` for `convert` of a trajectory, which has no map, keeps choosing the unit of the file written.

## Approaches

1. **Meters inside, converted where shown, typed, read or written, by one shared helper (picked).** Builds on `LengthUnit` and
   `unitOf`. Saved projects are unaffected. The work is finding every place that prints "m".
2. **Hold values in the map's unit inside the program.** Rejected: every algorithm, setting and saved file would need to know
   the unit, and a missed one would give wrong positions, not just a wrong label.

## How we know it is done

- A test opens a feet map and fails if any visible label, field suffix or table header in the window and its dialogs still
  says meters, outside the list under "What stays in meters".
- The same check over each report's text.
- A settings round trip in a feet map leaves every untouched value identical.

## Left to the builder

The shared helper's form, how labels are refreshed when a map is opened, and the order of the conversion work.
