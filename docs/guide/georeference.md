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
2. Choose **Tools → Georeference…**
3. **Coordinate system:** choose it from the list, or leave **Automatic** for UTM. Type to search by name or EPSG code. The list
   starts with the systems made for the recording's place, local ones first; untick **Only systems made for this place** to
   see all of some 5,000.
4. **Units:** those of the coordinate system, metres, or US survey feet. See [Units](#units).
5. **Antenna from lidar:** where the GPS antenna is, along the lidar's axes. If you leave it at 0, **heights are off by the
   antenna's height above the lidar**.
6. The bottom of the window says how well the path fits GPS. **Undo** goes back.

On the command line:

```bash
lio-sam-offline georeference maps/run1 survey.mcap --out maps/run1-utm --antenna 0,0,0.35
lio-sam-offline systems massachusetts                                     # find a code
lio-sam-offline georeference maps/run1 survey.mcap --out maps/run1-ma --epsg 2249
```

Bad fixes, for example near tall buildings, are left out as long as most are good. The path must be at least some 20 m long, or GPS
cannot tell which way it points.

## Units
Every map can be shown and exported in **metres** or **US survey feet**, whatever its coordinate system. Choose under **Units** on
the left of the viewer, in **Settings…**, or when georeferencing:

| Choice | Meaning |
|---|---|
| Those of the coordinate system | Feet for systems in US survey feet, otherwise metres |
| Metres, US survey feet | Always these. A system in the other unit is converted |

- **It applies to** LAS, PLY, PCD and CSV exports, elevations to clip, the coordinates and errors of landmarks, and the
  [survey report](report.md). Heights are converted too. Change it as often as you like; the map itself does not change.
- **Still in metres:** the mapping settings, the antenna position, Edit path and the 2D height slice, and the files in a map
  folder.
- **LAS files say which unit they use.** A system converted to its other unit keeps its name with "in US survey feet" or "in
  metres" added, and has no EPSG code, because it is no longer the standard one.
- On the command line, add `--units metres`, `--units us-survey-feet` or `--units system`.

Systems in **international feet**, official in a few US states, are not in the list: use the state's metric system, and
US survey feet or metres.

## What to know about the coordinates
- **Heights are above the WGS 84 ellipsoid,** as GPS receivers report them in ROS, not above sea level. The two can differ by
  tens of metres. For sea-level heights, use control points that have them.
- **Distances are true, not grid distances.** The map is not stretched to the projection. In UTM that makes up to 0.4 m of
  difference per kilometre from the middle of the map. Control points take this up.
- **Datums:** GPS works in WGS 84. For systems based on another datum, such as NAD83, the conversion can be 1 to 2 m off, and
  for old ones such as NAD27 tens of metres, unless the PROJ library has the right grid files.
- If the recording has several GPS topics, choose one with `--gps-topic` on the command line. The viewer uses all of them.

## LAS files
**Export → Map…** and choose LAS, or `lio-sam-offline export maps/run1-utm --out map.las`.

- LAS 1.4, in full coordinates to a thousandth of a metre or foot: nothing to add afterwards.
- Contains the coordinate system, the intensity, and for each point the GPS time of the keyframe that saw it.
- If the map's coordinates come from control points, the viewer asks for their system; on the command line use `--epsg`.
  This only names the system. It does not convert anything.
- Compressed LAZ is not written. Free tools such as `laszip` convert LAS to LAZ.
