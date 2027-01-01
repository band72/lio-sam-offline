# Making each file

Page 2 of 4 of [Submittals for Board review](submittals.md). Do these in this order, because the trajectory changes when you
adjust the map.

## Before you adjust

1. **Trajectory before adjustment:** Export → Trajectory, as CSV. Name it `trajectory-before.csv`.
2. Keep a copy of the map folder.

## Control and check points

The CSV that you bring in (File → Import → Surveyed points) has the columns `name,x,y,z,use`, with `use` set to control or check.
See [Control points](control-points.md). Submit it, and after adjusting also Export → Landmarks, which lists the surveyed and the
mapped position of every point and the difference.

Add what the program does not record: each point's survey accuracy, how and when it was measured, and by whom.

## Adjusted trajectory

Export → Trajectory, as CSV, named `trajectory-adjusted.csv`. It is a file of its own, separate from the map, with these columns:

| Columns | Holds |
|---|---|
| `time` | Seconds on the recording's clock |
| `x,y,z` | Position, in meters or US survey feet |
| `roll,pitch,yaw` | Attitude, in radians |
| `latitude,longitude` | Only with a named coordinate system |
| `sd_x,sd_y,sd_z,sd_roll,sd_pitch,sd_yaw` | Estimated accuracy, normally only after adjustment |

The accuracy columns are estimates, not measurements. Errors at check points are what show the accuracy.
See [Trajectory](trajectory.md).

## 3D edges and lines

[Checking the submittals](certifying-map.md) makes `edges-and-lines.ply` from the map: the feet and tops of straight walls, the
corners where they meet, and poles. Curbs, roof lines and other edges are not among them: draw those in other software, from
the point cloud, and say which software. The Export menu's PLY holds points only, and the DXF files hold the path, the lines to
control points and the loop links.

The program's measuring tools (Tools → Measure) are for checking distances. Their **Copy** button gives a table, not a drawing.

## Imagery

The program does not read, show or write images. Supply them from the camera's own software, and say how they were tied to the
map.

## Point cloud, report and audit trail

| Submittal | How |
|---|---|
| Point cloud | Export → Map, as LAS. See [Files and export](files.md) |
| Survey report | Export → Survey report, then print it to PDF. See [Survey report](report.md) |
| Errors at surveyed points | Export → Errors at surveyed points |
| Control lines, as a drawing | Export → Control and lead lines |
| Audit trail | Tools → Audit trail. See [Audit trail](audit.md) |
| Sealed files | Tools → Seal files, then sign the page by hand |

## Datum and metadata statement

Write down, in one document:

- the horizontal datum, the projection and the **vertical datum**
- the units, and for any PLY file the offset the program showed when it wrote it, which is not stored in the file
- the dates of the survey and the equipment, with serial numbers and calibration

The program writes heights as they are, without converting them. SBET, KML and GeoJSON are normally read as heights above the
ellipsoid: if your control used sea-level heights, say so, or leave those formats out.

Next: [How a submittal is checked](submittals-review.md)
