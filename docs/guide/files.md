# Files and export

[Guide](README.md) · Before: [Survey report](report.md) · Next: [Command line](command-line.md)

## Opening LAS and LAZ files
[LAS and LAZ files](viewer.md#las-and-laz-files) open in the viewer to look at and measure. They are not changed, and nothing is
exported from them.

## Export
In the viewer, under **Export**:

| | Format | Contains |
|---|---|---|
| **Map…** | `.las`, `.ply` or `.pcd` | All map points with intensity. [LAS](georeference.md#las-files) has full coordinates and suits survey software |
| **Trajectory…** | `.csv` | `time,x,y,z,roll,pitch,yaw`: seconds, the map's [units](georeference.md#units), and radians. Also `latitude,longitude` if the coordinate system is known, and the estimated accuracy if there is one |
| | `.sbet`, `.dxf`, `.kml`, `.geojson`, `.tum` | The path for [other programs](trajectory.md#formats) |
| **Landmarks…** | `.csv` | Position in the map, surveyed position and error of each landmark |
| **Control and lead lines…** | `.dxf` | Control points, the [lines from the path to them](control-points.md#draw-the-control-and-lead-lines), and their differences before and after Adjust |
| **Errors at surveyed points…** | `.csv` | How far the scans are from each [surveyed point](report.md#trajectory-errors-at-surveyed-points), for each pass, and where along the path |

### Only some elevations
After you choose the file name for **Map…**, the viewer asks which elevations to export. Press OK to export them all, or:

- **Keep only from … to …** clips the map: everything above and below is left out.
- **Leave out from … to …** cuts out a layer, such as a ceiling or treetops.

With both, the layer is cut out of what is kept. The number of points left is shown as you type. Elevations are the z values of
the exported LAS file, in its units: real ones after Adjust or Georeference, otherwise measured from where the recording
began. Only the file is clipped, never the map. The [height slice](viewer.md) in 2D is different: it only changes what you see, and
is measured from the path.

On the [command line](command-line.md#only-some-elevations), use `--only-z` and `--without-z`.

**Survey report…** is described [on its own page](report.md).

## The map folder
**Save map** and `process` both write this. `process` needs a new or empty folder.

| File | Contains |
|---|---|
| `GlobalMap.pcd` | The map |
| `transformations.pcd` | The path: one position and orientation per keyframe |
| `keyframes.csv` | How many points each keyframe added, and its exact time in nanoseconds (`time_ns`) |
| `scans.csv` | Where the scanner was at every scan, also those between keyframes: relative to the keyframe before it |
| `misclosure.csv` | The [misclosure](settings.md#spreading-the-misclosure) of the run, in meters, and how much was spread. Only for runs that read the whole recording |
| `landmarks.csv` | Landmarks, if there are any |
| `origin.csv` | Real coordinates of the map's zero point in meters and the EPSG code, after Adjust or Georeference; the chosen units |
| `loops.csv` | Which keyframes loop closure matched to each other, if any |
| `unadjusted.pcd` | The path before Adjust, so that it can start again |
| `accuracy.csv` | Estimated accuracy of each keyframe in meters and radians, after Adjust or [Correct path](trajectory.md#correct-the-path-to-it). A height of 0 means unknown |
| `history.csv` | Whether the path was edited by hand and which surveyed points were there, whether a reference corrected and placed the path, which landmarks have placed and bent it, whether the whole map was moved onto them last, and how its points were [rebuilt](editing.md#rebuild-from-the-recording), whether the path was changed since and which landmarks were marked before, for the [report](report.md#asprs-statements) |
| `audit-trail.csv` | Every step that changed the map, with hashes: the [audit trail](audit.md). Do not edit it, nor save it from a spreadsheet |

Keep them together. Editing needs the first three.

### Saving
- **Save map** (Ctrl+S, or the button at the right end of the menu bar) becomes active when there is something to save. A new
  map asks for a folder name the first time. After that it saves to the same folder, also when you opened the map from there.
- The version before is kept in the subfolder `previous-version`, one version back. To return to it, open that folder. Your own
  files in the folder, such as `map.las`, are not touched.
- **Save map as…** (Ctrl+Shift+S) saves to a new folder and leaves the old one as it is. Use it before changes you may want to undo later.
- **Close map** (Ctrl+W) and **Exit** (Ctrl+Q) offer to save first.

## Coordinates
- **At first:** the map starts at 0, 0, 0 where the recording began, with z up.
- **After Adjust or Georeference:** LAS and CSV exports are in full coordinates. PLY and PCD files are relative to a point nearby, because their
  numbers are too short for large coordinates. The viewer and the command line say what to add when they export; add it when you open the map in another program;
  CloudCompare calls this *Global Shift*.
