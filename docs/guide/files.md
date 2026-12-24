# Files and export

[Guide](README.md) · Before: [Control points](control-points.md) · Next: [Command line](command-line.md)

## Export
In the viewer, under **Export**:

| | Format | Contains |
|---|---|---|
| **Map…** | `.ply` or `.pcd` | All map points with intensity. Opens in CloudCompare and similar programs |
| **Trajectory…** | `.csv` | `time,x,y,z,roll,pitch,yaw`: seconds, metres and radians |
| **Landmarks…** | `.csv` | Position in the map, surveyed position and error of each landmark |

LAS export and placing a map from GPS alone are not available yet; see [TODO.md](../../TODO.md).

## The map folder
**Save map folder…** and `process` both write this. The folder must be new or empty: existing files are never replaced.

| File | Contains |
|---|---|
| `GlobalMap.pcd` | The map |
| `transformations.pcd` | The path: one position and orientation per keyframe |
| `keyframes.csv` | How many points each keyframe added, and its exact time in nanoseconds (`time_ns`) |
| `landmarks.csv` | Landmarks, if there are any |
| `origin.csv` | Survey coordinates of the map's zero point, after Adjust |

Keep them together. Editing needs the first three.

## Coordinates
- **Before Adjust:** the map starts at 0, 0, 0 where the recording began, with z up.
- **After Adjust:** CSV exports are in survey coordinates. Map files are relative to the point in `origin.csv`, because their
  numbers are too short for large coordinates. **Add those three values** when you open the map in another program;
  CloudCompare calls this *Global Shift*.
