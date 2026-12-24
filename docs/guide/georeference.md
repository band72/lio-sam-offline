# Georeferencing and LAS

[Guide](README.md) · Before: [Control points](control-points.md) · Next: [Survey report](report.md)

A new map starts at 0, 0, 0 and points in any direction. There are two ways to put it in real coordinates:

| | Control points | GPS |
|---|---|---|
| Needs | At least two surveyed points placed in the map | GPS fixes in the recording |
| Accuracy | Centimetres, near the points | That of the receiver: often 1 m or more, or centimetres with RTK |
| Corrects drift | Yes, it bends the path | No, it only turns and shifts the whole map |
| Do it with | [Adjust map](control-points.md) | **Georeference…**, below |

You can do both: georeference first, then adjust. If the control points turn out to be more than 1 km from where GPS put the map,
Adjust stops, because their coordinates are then in another system.

## With GPS, in the viewer
1. Import the bag and **Run**, or open a map and import the bag it was made from.
2. Click **Georeference…**
3. **EPSG code:** leave empty for UTM, or enter another projected system in metres. You can look up codes at
   [epsg.io](https://epsg.io).
4. **Antenna from lidar:** where the GPS antenna is, along the lidar's axes. If you leave it at 0, **heights are off by the
   antenna's height above the lidar**.
5. The bottom of the window says how well the path fits GPS. **Undo** goes back.

On the command line:

```bash
lio-sam-offline georeference maps/run1 survey.mcap --out maps/run1-utm --antenna 0,0,0.35
```

Bad fixes, for example near tall buildings, are left out as long as most are good. The path must be at least some 20 m long, or GPS
cannot tell which way it points.

## What to know about the coordinates
- **Heights are above the WGS 84 ellipsoid,** as GPS receivers report them in ROS, not above sea level. The two can differ by
  tens of metres. For sea-level heights, use control points that have them.
- **Distances are true, not grid distances.** The map is not stretched to the projection. In UTM that makes up to 0.4 m of
  difference per kilometre from the middle of the map. Control points take this up.
- **Datums:** GPS works in WGS 84. For systems based on another datum, such as NAD83, the conversion can be 1 to 2 m off unless
  the PROJ library has the right grid files.
- If the recording has several GPS topics, choose one with `--gps-topic` on the command line. The viewer uses all of them.

## LAS files
**Export → Map…** and choose LAS, or `lio-sam-offline export maps/run1-utm --out map.las`.

- LAS 1.4, in full coordinates to the millimetre: nothing to add afterwards.
- Contains the coordinate system, the intensity, and for each point the GPS time of the keyframe that saw it.
- If the map's coordinates come from control points, the viewer asks for their EPSG code; on the command line use `--epsg`.
  This only names the system. It does not convert anything.
- Compressed LAZ is not written. Free tools such as `laszip` convert LAS to LAZ.
