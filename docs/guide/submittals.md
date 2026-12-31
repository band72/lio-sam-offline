# Submittals for Board review

What to hand in so that a Board can review a 3D map made with LIO-SAM Viewer. This is a **recommended** minimum, not any Board's
rule: ask your Board what it requires. A 3D model on its own does not show that it is accurate.

This is page 1 of 4:

1. **The list** (this page)
2. [Making each file](submittals-files.md)
3. [How a submittal is checked](submittals-review.md)
4. [Checking a folder of submittals automatically](certifying-map.md)

## The minimum package

| | Submittal | Format | From this program |
|---|---|---|---|
| 1 | Survey control points and check points | CSV | Yes. Add each point's survey accuracy, method and date yourself |
| 2 | 3D edges and lines, for measuring | PLY with line segments; DXF as well if the Board allows | PLY only, from **Tools → Certifying map…**: wall, corner and pole lines. Draw the rest in other software |
| 3 | Imagery | Orthophoto with map coordinates, or photos with position, direction and time | **No.** It does not handle images |
| 4 | Adjusted trajectory, as a file of its own | CSV | Yes |
| 5 | Trajectory before adjustment | CSV | Yes, if you export it **before** you adjust |
| 6 | Point cloud | LAS or LAZ | LAS. Points are not classified |
| 7 | Survey report and errors at surveyed points | PDF and CSV | Yes |
| 8 | Audit trail, settings and the original recording | Map folder and recording | Yes. Keep the recording |
| 9 | Datum and metadata statement | Document | **No.** Write it yourself |
| 10 | Certification, and calibration records of the scanner | Signed and sealed | The report has a signature line. The rest is yours |

**Check points are part of the minimum.** A check point is surveyed like a control point but never used to adjust the map, so it
shows how accurate the map is. Without check points nobody can tell.

Next: [Making each file](submittals-files.md)
