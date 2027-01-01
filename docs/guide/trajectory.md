# Trajectory

[Guide](README.md) · Before: [Editing the path](editing.md) · Next: [Control points](control-points.md)

See how good the path is, compare it with another trajectory, correct it to a better one, and exchange it with other programs.

![The Trajectory panel below the map: the difference between the path and GPS, in east, north and height](../images/trajectory.png)

## The Trajectory panel
It is below the map. **View → Panels** hides and shows it.

| Tab | Shows |
|---|---|
| **Graph** | Height, speed, heading, roll and pitch, estimated accuracy, or the difference from the reference; by distance or by time |
| **Positions** | Every position with its time, coordinates, angles, accuracy and distance from the reference |
| **Checks** | Places that deserve a look: jumps, holes, uncertain stretches, and stretches far from the reference. Click one to select it and go there |

In the graph: click to go to a position, drag to [select a stretch](editing.md#select-a-part), wheel to zoom, double-click to show all.

**To type a coordinate,** double-click an easting, northing or height under **Positions**. The path nearby follows, over the
**Blend** distance of Edit path (10 m, unless you change it while a stretch is selected). This suits one position that you know; for
more, use [control points](control-points.md). A comma may separate decimals or thousands: the number closer to the old one is meant.

## Correct the heights
Choose **Height** above the graph. It shows the profile of the path:

![The height graph: final adjusted path in blue with square grips, the path before Adjust dashed, and one grip being dragged](../images/height-grips.png)

| In the graph | Is |
|---|---|
| Blue line | The path as it is now: **Final adjusted** after Adjust, **Final, edited** once you have changed it by hand |
| Dashed gray line | The path **Before Adjust**, or **As opened** if you only edited it. It is not saved once you have edited the path after Adjust |
| Green diamond | Where the path would have to be for that surveyed point to be at its surveyed height. Hollow: a check point. An arrow at the edge: outside the picture |
| Squares | The grips |

- **Drag a grip** up or down. The path follows smoothly up to the grips beside it, which stay. The label says how much you moved it, and how
  far that is from the surveyed height. The map points follow when you let go. **Undo** goes back.
- **Hold Shift** for ten times finer movement. Or zoom in with the wheel: the heights fill the graph again.
- **Double-click a grip** to type its height.
- Close to a full green diamond, the grip goes exactly there.
- **Right-click** to add a grip, or to remove one. **Grips** above the graph hides them.

There is a grip at both ends, at each surveyed point, and between them. Only heights change: not x, y, nor tilt.

> **Adjust first.** It weighs all measurements together; grips are for what it leaves over. Setting the path to a single point
> also takes over the error with which that point was surveyed and placed.

- Where the path comes by the same place again, move both passes alike, or the floor there becomes double. The message warns if a loop comes apart.
- Do not set the path to a check point: its error would no longer show how accurate the map is. The grips do not go there by themselves.
- After an edit by hand the estimated accuracy is no longer known, and the [report](report.md) says that the path was edited. A line below the map asks why: that goes into the [audit trail](audit.md), with where and by how much.
- After Adjust, the [path shift](viewer.md#path-shift) opens in place of this panel. Close it to come back.

## Compare it with a reference
A reference is any other trajectory of the same recording, ideally one that is clearly more accurate, such as post-processed
GNSS/INS.

1. **Import reference…** and choose the file. Or **Use the bag's GPS**.
2. Check the coordinate system, the clock and the lever arm. The program fills in what the file says.
   - **Times are:** what the file's times count. SBET files use GPS seconds of the week; that is converted, leap seconds included.
   - **Time offset:** if the two clocks differ, tick **Find it by comparing the shapes**. This needs turns or changes of speed,
     and no repeated laps. If the map has drifted by meters, the result can be wrong by some tenths of a second: a known offset is better.
   - **Its point, x, y, z from lidar:** where the point that the file describes sits, such as the antenna, measured from the lidar
     along its own axes: x forward, y left, z up.
3. Read the difference in the graph and the summary. If the map has no coordinates yet, only the shapes are compared.

## Correct the path to it
**Correct path…** bends the path to the reference and takes the map points along:

- Each position counts as much as its accuracy says. Where the reference has a gap, the scans keep the shape.
- Positions that contradict the rest, such as GPS reflected by buildings, are left out. The message says how many, and the
  command line also where.
- The reference may have long pauses between its positions: the scans know the way there.
- Surveyed control points in the map count as well, even a single one.
- Afterward **Estimated accuracy** shows how well each position is known.

A reference can only make the map better where it is better than the map. Plain GPS is good for placing a map, but
its errors of meters are larger than those of a good run. Tell the program the real accuracy of the reference: a number that is too
small bends the map to errors.

**What it cannot find:** a reference that is wrong for a long stretch, and enters and leaves it smoothly. Tried with one stated as
good to 2 cm, the path followed an error of 1 m that lasted 90 s, and one of 0.3 m that lasted 30 s. The estimated accuracy did not
show it. So look at the quality that the GNSS software gives, and put check points where the sky was poor.

**Undo** goes back. Correcting again starts from the corrected path; **Undo** first to start over.

> **Is it accurate?** The estimate follows from the accuracy you gave, and the difference from the reference that was used is
> always small. Only [check points](report.md#control-points-and-check-points) or a second, independent reference measure the
> accuracy of the result.

## Formats

| Format | Import | Export | Notes |
|---|---|---|---|
| SBET (`.sbet`, `.out`) with SMRMSG accuracy | ✅ | ✅ (`.sbet`) | Applanix POSPac and most lidar software. The accuracy file is found by its name (`sbet_…` and `smrmsg_…`, or the same name ending in `.smrmsg`) |
| RTKLIB solution (`.pos`) | ✅ | | With its accuracy and kind of solution |
| NMEA log with GGA sentences | ✅ | | Accuracy as usual for each kind of solution |
| Text with named columns (`.csv`, `.txt`) | ✅ | ✅ | See below |
| TUM (`.tum`) | ✅ | ✅ | SLAM programs and [evo](https://github.com/MichaelGrupp/evo) |
| A map folder of this program | ✅ | ✅ | To compare two runs. Import only on the [command line](#on-the-command-line) |
| DXF 3D polyline | | ✅ | CAD |
| KML, GeoJSON | | ✅ | Google Earth, GIS |

**Text files** need a line with column names, in any order: a time (`time`, `gps_time`, …) and either `easting`, `northing`, `height` or
`latitude`, `longitude`, `height`. Also read if present: `roll`, `pitch`, and `yaw` (counter-clockwise from east) or `heading` (clockwise
from true north); accuracies (`sd_east`, `sd_north`, `sd_up`); `quality`. The program says what it assumed.

- Numbers may have decimal commas if semicolons or tabs separate the columns.
- Units can stand behind a name: `height (m)`, `easting_ft`, `roll (deg)`. Without: eastings and northings are in the unit of their
  coordinate system, and heights that come with latitudes are in meters.
- If a file has both eastings and latitudes, and its eastings are not in the system you choose, the latitudes are used.

TUM files are taken to be in meters, whatever the coordinate system's unit is.

**Export** asks which positions to write: keyframes, every scan, or a fixed number per second.

**Close it** draws a line from the end of the path back to its start, for a closed outline in DXF, KML and GeoJSON. It changes only the
drawing. The other formats hold measured positions, so there it is not offered.

If the accuracy is known, SBET export also writes it, to a file with the same name ending in `.smrmsg`. If it is not known but such a
file is already there, the export stops, as other programs would take the old accuracy for that of the new file.

SBET files are in latitude and longitude of WGS 84 with ellipsoidal heights, so the map must be georeferenced. Speeds are calculated from the path;
accelerations and turning rates are written as 0.

## Heights
SBET, RTKLIB and KML heights are above the ellipsoid. A survey in another height system, such as NAVD 88, differs by tens of
meters. The program does not convert heights: use a reference and control points in the same height system.

## On the command line

```bash
lio-sam-offline compare maps/raw flight.sbet --antenna 0.1,0,0.35 --out differences.csv
lio-sam-offline correct maps/raw flight.sbet --antenna 0.1,0,0.35 --out maps/corrected
lio-sam-offline report maps/corrected --reference other.pos --out report.html
lio-sam-offline export maps/corrected --out path.sbet --positions 200
lio-sam-offline convert flight.sbet --epsg 32619 --out flight.csv
```

All options: [Command line](command-line.md#trajectories).

For programmers: [plugins/trajectory](../../plugins/trajectory/README.md).
