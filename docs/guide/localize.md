# Localize: the very last step

[Guide](README.md) · Before: [Control points](control-points.md)

**Localize** puts the finished map into the coordinates that you need, such as those of a site's own grid, without changing its
shape. It turns the map about the vertical, shifts it and, only if you ask, scales it horizontally. It never tilts it: the map is
level already.

Do it **after all adjustments**: [editing](editing.md), [Adjust map](control-points.md#4-adjust) and the rest. Nothing needs to
come after it.

## The points
- **Source:** where a point is in the map now. Place a [landmark](control-points.md#3-show-where-they-are) on it.
- **Target:** the coordinates it must have. These are the landmark's surveyed coordinates, or a CSV file.

They are matched by name. Each point says what it constrains, with **H** and **V** in the landmark table, or in the file:

| Point | In the file | Constrains |
|---|---|---|
| 3D | `P1,5000.00,2000.00,10.25` | Position and height |
| 2D | `P2,5080.00,2000.00` (no height) | Position |
| Height only | `P3,5040.00,2030.00,10.80,vertical` | Height; its x and y are not used |
| Check | `P4,5040.00,1970.00,10.10,check` | Nothing: it tests the result |

You need **two points with H**, or **three to scale**, more than 1 m apart. Use points far apart, around the area that matters,
and more than the fewest: with only those, small errors prove nothing.

## In the viewer
1. Place the landmarks and give them the target coordinates (**Import CSV…** replaces the coordinates of points of the same
   name). Give every surveyed point coordinates in the same system.
2. Choose **Tools → Localize: the very last step…**.
3. Read what it would do: the turn, the shift, the scale, and what would be left at each point. Tick **Also scale horizontally**
   if distances must change to fit, as between a grid and the ground.
4. Click **Apply**. **Undo** takes it back. **Save** as for any change.

## On the command line
```text
lio-sam-offline localize MAP --out FOLDER --control POINTS.csv [--scale yes]
```

`MAP` stays as it is, and the localized map is written to `FOLDER`. A point that is not placed as a landmark can be given by its
coordinates in the map as it is: `--source NOW.csv`, with lines `name,x,y,z`. `--epsg` says which system the targets are in, if it
is a named one other than the map's; `--units` the unit of the target file, which becomes the map's; `--source` is in the map's unit. See `lio-sam-offline localize --help`.

## A LAS or LAZ file
A point cloud from any maker can be localized, in the viewer or on the command line. The original is left as it is.

In the viewer:

1. Open the file, and choose **Tools → Localize LAS or LAZ file…**
2. **Load coordinates…**: a CSV with `name,x,y,z[,use]` for each point, where it must be, in the file's own units.
3. Press **Pick point on model** and click each point in the map, in the order of the list. Its x, y and z are filled in, and you can type them instead. With
   **Snap** on, a building corner or pole gives its foot, at ground height. To pick one again, select its row and press the
   button; double-click it to look there.
4. Read what would be left at each point, then **Save new file…**. Beside it are written the report and the points that you
   clicked, as `…-picked.csv`.

A very large file is shown thinned, so click on features that are still clear. The new file keeps every point. To name a new
coordinate system, use the command line.

On the command line:

```text
lio-sam-offline localize-las IN.las --control TARGETS.csv --source NOW.csv --out OUT.las [--scale yes] [--epsg CODE]
```

- `NOW.csv` says where the points are in the file now, and `TARGETS.csv` where they must be. Both have lines
  `name,x,y,z[,use]`, **in the file's own units**, and points are matched by name. The rules for [the points](#the-points) are
  the same.
- Every point is kept, noise and withheld ones too, with its class, intensity, color and time. Only x, y, z and the file's
  header change. `IN.las` is left as it is.
- LAZ is read, but the new file is always LAS.
- The coordinate system of the file is kept, unless the points move more than 100 m: then it is removed. `--epsg` names the
  system of the targets, which is written into the new file.
- `OUT.txt`, beside the new file, holds the turn, shift, scale, what is left at each point, warnings, and the SHA-256 of the
  files read and written. Keep it: a LAS file has no audit trail.
- Files in longitude and latitude cannot be localized.

## What it reports
The turn, the scale in parts per million (ppm), the shift, and at each point the difference **map minus target** in north (dN),
east (dE) and height (dH), with their RMS. Check points are listed and totaled apart. All of it goes into the
[audit trail](audit.md).

It warns when:

- the points are close together for a map this large,
- the scale differs from 1 by more than 1000 ppm, which is more than grid and ground differ by: check the units,
- without a scale, the two points are not as far apart in the map as their coordinates say,
- only the fewest points are used,
- no point constrains height, so heights stay as they were.

## Good to know
- **It is done once.** A localized map says so, and localizing it again takes `--again yes`, or the tick in the dialog.
- **Another system.** If a control point moves more than 100 m, or `--epsg` names another system, the map loses the name (EPSG
  code) of the old one unless you give the new one. On the command line, surveyed points that are not in the control file then
  lose their old coordinates in the new map. If the targets are in the map's own system, say so with `--epsg`: then nothing is
  dropped, however far the map moves.
- **Its points never check the map.** Whatever shaped the map before, and what localized it, is remembered in old and new
  coordinates. [Certifying map](certifying-map.md) leaves them out, under any name.
- **It refuses** points that are left more than 1 m apart (RMS), and a file with northing before easting. More than 5 cm is
  warned about, and so is a scale that would fit better when you did not ask for one.
- **A scale** makes distances in the map differ from those measured. It applies to positions and points, not heights.
  [Rebuild](editing.md#rebuild-from-the-recording) keeps it.
- Reading the recording again with **Run** makes a new map, which is not localized.
- To move onto control without leaving the coordinate system, [Best fit map](control-points.md#5-best-fit-map-the-last-step)
  does much the same without a scale.
