# Files and export

[Guide](README.md) · Before: [Survey report](report.md) · Next: [Command line](command-line.md)

## Export
In the viewer, under **Export**:

| | Format | Contains |
|---|---|---|
| **Map…** | `.las`, `.ply` or `.pcd` | All map points with intensity. [LAS](georeference.md#las-files) has full coordinates and suits survey software |
| **Trajectory…** | `.csv` | `time,x,y,z,roll,pitch,yaw`: seconds, metres and radians. Also `latitude,longitude` if the coordinate system is known |
| **Landmarks…** | `.csv` | Position in the map, surveyed position and error of each landmark |

**Survey report…** is described [on its own page](report.md).

## The map folder
**Save map folder…** and `process` both write this. The folder must be new or empty: existing files are never replaced.

| File | Contains |
|---|---|
| `GlobalMap.pcd` | The map |
| `transformations.pcd` | The path: one position and orientation per keyframe |
| `keyframes.csv` | How many points each keyframe added, and its exact time in nanoseconds (`time_ns`) |
| `landmarks.csv` | Landmarks, if there are any |
| `origin.csv` | Real coordinates of the map's zero point and the EPSG code, after Adjust or Georeference |
| `unadjusted.pcd` | The path before Adjust, so that it can start again |

Keep them together. Editing needs the first three.

## Coordinates
- **At first:** the map starts at 0, 0, 0 where the recording began, with z up.
- **After Adjust or Georeference:** LAS and CSV exports are in full coordinates. PLY and PCD files are relative to the point in `origin.csv`, because their
  numbers are too short for large coordinates. **Add those three values** when you open the map in another program;
  CloudCompare calls this *Global Shift*.
