# Trajectory

[Guide](README.md) · Before: [Editing the path](editing.md) · Next: [Control points](control-points.md)

See how good the path is, compare it with another trajectory, correct it to a better one, and exchange it with other programs.

![The Trajectory panel below the map: the difference between the path and GPS, in east, north and height](../images/trajectory.png)

## The Trajectory panel
Click **Trajectory** at the top to show it.

| Tab | Shows |
|---|---|
| **Graph** | Height, speed, heading, roll and pitch, estimated accuracy, or the difference from the reference; by distance or by time |
| **Positions** | Every position with its time, coordinates, angles, accuracy and distance from the reference |
| **Checks** | Places that deserve a look: jumps, holes, uncertain stretches, and stretches far from the reference. Click one to go there |

In the graph: click to go to a position, drag to [select a stretch](editing.md#select-a-part), wheel to zoom, double-click to show all.

**To type a coordinate,** double-click an easting, northing or height under **Positions**. The path nearby follows, over the
**Blend** distance of Edit path. This suits one position that you know; for more, use [control points](control-points.md).

## Compare it with a reference
A reference is any other trajectory of the same recording, best one that is clearly more accurate, such as post-processed
GNSS/INS.

1. **Import reference…** and choose the file. Or **Use the bag's GPS**.
2. Check the coordinate system, the clock and the lever arm. The program fills in what the file says.
   - **Times are:** what the file's times count. SBET files use GPS seconds of the week; that is converted, leap seconds included.
   - **Time offset:** if the two clocks differ, tick **Find it by comparing the shapes**. This needs turns or changes of speed.
   - **Its point, x, y, z from lidar:** where the point that the file describes sits, such as the antenna, measured from the lidar
     along its own axes: x forward, y left, z up.
3. Read the difference in the graph and the summary. If the map has no coordinates yet, only the shapes are compared.

## Correct the path to it
**Correct path…** bends the path to the reference and takes the map points along:

- Each position counts as much as its accuracy says. Where the reference has a gap, the scans keep the shape.
- Positions that contradict the rest, such as GPS reflected by buildings, are left out. The message says how many.
- Surveyed control points in the map count as well.
- Afterwards **Estimated accuracy** shows how well each position is known.

A reference can only make the map better where it is better than the map. Plain GPS is good for placing a map, but
its errors of metres are larger than those of a good run. Tell the program the real accuracy of the reference: a number that is too
small bends the map to errors.

**Undo** goes back. Correcting again starts from the corrected path; **Undo** first to start over.

> **Is it accurate?** The estimate follows from the accuracy you gave, and the difference from the reference that was used is
> always small. Only [check points](report.md#control-points-and-check-points) or a second, independent reference measure the
> accuracy of the result.

## Formats

| Format | Import | Export | Notes |
|---|---|---|---|
| SBET (`.sbet`, `.out`) with SMRMSG accuracy | ✅ | ✅ | Applanix POSPac and most lidar software. The accuracy file is found by its name (`sbet_…` and `smrmsg_…`, or the same name ending in `.smrmsg`) |
| RTKLIB solution (`.pos`) | ✅ | | With its accuracy and kind of solution |
| NMEA log with GGA sentences | ✅ | | Accuracy as usual for each kind of solution |
| Text with named columns (`.csv`, `.txt`) | ✅ | ✅ | See below |
| TUM (`.tum`) | ✅ | ✅ | SLAM programs and [evo](https://github.com/MichaelGrupp/evo) |
| A map folder of this program | ✅ | ✅ | To compare two runs |
| DXF 3D polyline | | ✅ | CAD |
| KML, GeoJSON | | ✅ | Google Earth, GIS |

**Text files** need a line with column names, in any order: a time (`time`, `gps_time`, …) and either `easting`, `northing`, `height` or
`latitude`, `longitude`, `height`. Also read if present: `roll`, `pitch`, and `yaw` (counter-clockwise from east) or `heading` (clockwise
from north); accuracies (`sd_east`, `sd_north`, `sd_up`); `quality`. The program says what it assumed.

**Export** asks which positions to write: keyframes, every scan, or a fixed number per second.

SBET files are in latitude and longitude of WGS 84 with ellipsoidal heights, so the map must be georeferenced. Speeds are calculated from the path;
accelerations and turning rates are written as 0.

## Heights
SBET, RTKLIB and KML heights are above the ellipsoid. A survey in another height system, such as NAVD 88, differs by tens of
metres. The program does not convert heights: use a reference and control points in the same height system.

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
