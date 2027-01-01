# Clean map

Takes out of a map what is not part of the place.

- **Your own vehicle.** Returns from its body trail along the whole path. Give its box in the scanner's frame,
  `selfBox: [xmin, xmax, ymin, ymax, zmin, zmax]` in metres, in the params file, and they are dropped while mapping.
- **Things that moved,** such as passing cars and people: removed afterwards, where scans made at other times from nearby see
  past the place. Needs the path to pass nearby more than a few seconds apart.

A car or an RV that stood still during the recording cannot be told from a building, and stays.

```
lio-sam-offline clean MAP --out FOLDER [--self-box XMIN,XMAX,YMIN,YMAX,ZMIN,ZMAX] [--moving no]
```

The cleaned map is written to a new folder; the original is left as it is.

In the viewer: Tools → Clean map. It asks for the box around the vehicle, filled in from the settings. Undo takes it back.
