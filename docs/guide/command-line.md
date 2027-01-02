# Command line

[Guide](README.md) · Before: [Files and export](files.md) · Next: [Troubleshooting](troubleshooting.md)

```text
lio-sam-offline info BAG (--sensor MODEL | --config PARAMS.yaml)
lio-sam-offline process BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER [--units UNITS]
lio-sam-offline rebuild MAP BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER [--spacing LENGTH] [--scans all|keyframes]
lio-sam-offline georeference MAP BAG --out FOLDER [--epsg CODE] [--antenna X,Y,Z] [--gps-topic TOPIC] [--units UNITS]
lio-sam-offline adjust MAP --out FOLDER [--control POINTS.csv] [--epsg CODE] [--units UNITS]
lio-sam-offline move-to-control MAP --out FOLDER [--control POINTS.csv] [--epsg CODE] [--units UNITS]
lio-sam-offline localize MAP --out FOLDER --control POINTS.csv [--source NOW.csv] [--scale yes] [--again yes]
                         [--epsg CODE] [--units UNITS]
lio-sam-offline localize-las IN.las --control TARGETS.csv --source NOW.csv --out OUT.las [--scale yes] [--epsg CODE]
lio-sam-offline clean MAP --out FOLDER [--self-box XMIN,XMAX,YMIN,YMAX,ZMIN,ZMAX] [--moving no]
lio-sam-offline merge FIRST SECOND --out FOLDER
lio-sam-offline status MAP
lio-sam-offline slam-log MAP --out FILE.csv|.html
lio-sam-offline report MAP --out REPORT.html [--bag BAG] [--antenna X,Y,Z] [--gps-topic TOPIC]
                       [--project TEXT] [--client TEXT] [--surveyor TEXT] [--notes TEXT] [--units UNITS]
                       [--survey-accuracy HORIZONTAL,HEIGHT] [--reference REFERENCE, with its options]
                       [--point-errors ERRORS.csv]
lio-sam-offline export MAP --out FILE [--epsg CODE] [--only-z LOW,HIGH] [--without-z LOW,HIGH] [--units UNITS]
lio-sam-offline export MAP --out PATH [--positions keyframes|scans|PER_SECOND] [--epsg CODE] [--units UNITS]
lio-sam-offline compare MAP REFERENCE [--out DIFFERENCES.csv] [--fit yes] [REFERENCE OPTIONS]
lio-sam-offline correct MAP REFERENCE --out FOLDER [--accuracy LENGTH] [REFERENCE OPTIONS]
lio-sam-offline convert TRAJECTORY --out PATH [--epsg CODE] [--units UNITS] [--clock CLOCK] [--accuracy-file FILE]
lio-sam-offline audit MAP [--out TRAIL.html|.csv] [--recording BAG] [--file FILE] [--expect FINGERPRINT]
lio-sam-offline seal MAP FILE... --out SIGNATURE.txt --surveyor NAME --psm NUMBER --description TEXT [--business TEXT]
lio-sam-offline check-seal SIGNATURE.txt [--expect SHA256]
lio-sam-offline systems TEXT
lio-sam-offline sensors
lio-sam-offline settings MODEL --out PARAMS.yaml
lio-sam-offline topics FILE [--sensor MODEL | --config PARAMS.yaml] --out FOLDER
lio-sam-offline certifying-map FOLDER --out RESULTS
lio-sam-viewer [MAP]
```

| Command | Does |
|---|---|
| `info` | Counts scans, IMU samples and GPS fixes. Quick way to check a recording and its settings |
| `process` | Builds a map into a new or empty folder. Shows progress. Writes `ROSTOPICS.md` and `RUN-Config.md`, [every setting it used by sensor](../../plugins/report-config/README.md), beside the map |
| `rebuild` | Puts all points of a recording on the path of its map, as corrected: [Rebuild](editing.md#rebuild-from-the-recording). `--spacing` thins them, to 0.05 m unless you say otherwise; 0 keeps every point |
| `georeference` | Puts a map in real coordinates with [GPS](georeference.md) |
| `adjust` | Adjusts to the landmarks in the map folder; `--control` replaces their surveyed coordinates, read in `--epsg` and `--units` |
| `move-to-control` | As [Best fit map](control-points.md#5-best-fit-map-the-last-step): shifts and turns the whole map onto the landmarks, without bending it, and lists what is left at each. Options as for `adjust` |
| `localize` | The very last step: [turns, shifts and if asked scales](localize.md) the finished map so that points get given coordinates |
| `localize-las` | The same for [a LAS or LAZ file](localize.md#a-las-or-laz-file) from any maker, into a new LAS file |
| `clean` | Removes the vehicle and [things that moved](viewer.md#clean-map), into a new map folder |
| `merge` | Makes one map from [two drives](#merging-two-drives) over the same ground |
| `status` | Lists the [survey steps](viewer.md#survey-steps) the map has behind it |
| `slam-log` | Writes the [warnings](viewer.md#slam-warnings) of the run that made the map |
| `report` | Writes the [survey report](report.md). `--point-errors` also writes the [errors at surveyed points](report.md#trajectory-errors-at-surveyed-points) as a table |
| `export` | Writes the map as `.las`, `.ply` or `.pcd`, or the path as `.csv`, `.sbet`, `.tum`, `.dxf`, `.kml` or `.geojson` |
| `compare` | Measures the path against a [reference](trajectory.md#compare-it-with-a-reference) |
| `correct` | Bends the path to a [reference](trajectory.md#correct-the-path-to-it) |
| `convert` | Changes a trajectory file into another format |
| `audit` | Lists what was done to a map and checks its [audit trail](audit.md), its files, and the recording it was made from. `--file` says in which step a file was exported |
| `seal` | Writes a [signature file](audit.md#sealing-files) for files to deliver, and the page to print, sign and seal |
| `check-seal` | Checks the files beside a signature file. `--expect` is the SHA-256 on the signed page |
| `systems` | Lists coordinate systems by name, place or code, such as `systems texas` |
| `certifying-map` | Checks each submitted map in a folder against [ASPRS 2024 and NSSDA](certifying-map.md), and writes the reports |
| `sensors` | Lists the models, yours too ([saved in the viewer](settings.md)) |
| `settings` | Writes a model's settings to a file, for you to change |
| `topics` | Writes `ROSTOPICS.md`: what a recording, LAS, PLY, PCD or pcap file holds and, with settings, [where they disagree](../../plugins/ros-topics/README.md). `process` writes one into each map folder |

- `BAG` is a `.mcap`, `.db3` or `.bag` file, or a folder with one [recording](recordings.md), which may be split into parts.
- `MODEL` is a name from `sensors`, such as `livox/mid360`, or `mine/…` for one you saved.
- `UNITS` is `meters`, `us-survey-feet` or `system`: the unit of the files read, or of a written trajectory. A map's own unit
  [comes from its source](georeference.md#units) and is kept in the map folder.
- Commands that change a map, `export`, `report` and `seal` also take `--by NAME` and `--reason TEXT`, for the [audit trail](audit.md).
- `export`, `report` and `seal` add a step to the audit trail in the map folder. If they cannot, they say so and still write the file.
- `--close-outline yes` with `export` draws a line from the end of the path [back to its start](trajectory.md#formats), in `.dxf`, `.kml`
  and `.geojson`.
- `MAP` is a map folder, or a `.pcd` or `.ply` file.

**Stopping:** Ctrl+C ends `process` early and saves the map so far. A second Ctrl+C stops at once without saving.

**Exit codes:** 0 success, 1 error, 2 wrong usage, 3 `audit` or `check-seal` found something wrong, 130 stopped with Ctrl+C.

**Repeatable:** the same bag and settings give the same map every time, on any number of cores.

## From recording to LAS

```bash
lio-sam-offline process survey.mcap --sensor velodyne/vlp16 --out maps/raw
lio-sam-offline georeference maps/raw survey.mcap --out maps/utm
lio-sam-offline report maps/utm --bag survey.mcap --out report.html
lio-sam-offline export maps/utm --out map.las
```

Each step writes a new folder or file and leaves its input as it was.

### Trajectories
`REFERENCE` is a [trajectory file](trajectory.md#formats), another map folder, or a recording with GPS. Its options, all optional:

| Option | Meaning |
|---|---|
| `--antenna X,Y,Z` | The point it describes, from the lidar, in the map's unit: forward, left, up |
| `--time-offset SECONDS` | Added to its times. `auto` finds it by comparing the shapes |
| `--clock` | `unix`, `gps` (since 1980), `gps-week` or `utc-week`, if the program guesses wrongly. Not used for files that say it themselves |
| `--epsg CODE`, `--units UNITS` | Of its coordinates, if they are eastings and northings |
| `--accuracy-file FILE` | The SMRMSG file of an SBET, if it is not beside it |
| `--gps-topic TOPIC` | In a recording with several GPS receivers |

- `correct --accuracy` is one standard deviation of the reference in each direction. Without it: as the file says, or usual
  for its kind of solution.
- `correct --epsg` with a reference in latitude and longitude chooses the coordinate system of a map that has none.
- `compare --fit yes` compares only the shapes, also if both are in the same place.
- `--units` says what unit the input files are in. It never converts a map: if it differs from the map's unit, the command stops
  and says why. For `convert`, and for exporting a path file, it is the unit written. See [Units](georeference.md#units).
- With `--control` and no `--units`, the file is read in the map's unit, or in that of the `--epsg` system if that is not the
  map's system.
- `LENGTH`, `--antenna`, `--self-box` and `--survey-accuracy` are in the map's unit: feet for a map in feet.
- `process` and `rebuild` make maps in meters, as recordings are.
- `convert --epsg` says which system the file is in; for files with latitudes and longitudes, which one you want.

### Only some elevations
```bash
lio-sam-offline export maps/utm --out floor1.las --only-z 10,13.5
lio-sam-offline export maps/utm --out no-ceiling.las --without-z 12.8,13.2
lio-sam-offline export maps/utm --out below-20m.las --only-z ,20
```
In the map's coordinates and units. Leave out a number for no limit on that side. Both options can be used together. See
[Files and export](files.md#only-some-elevations).

## Merging two drives
`lio-sam-offline merge FIRST SECOND --out FOLDER` places the second map by two or more landmarks named the same in both, or by
the survey coordinates of both, and then fits it to the first where their scans overlap. It is turned and shifted as a whole,
not bent, so adjust the merged map to control afterward. It refuses maps in different coordinate systems, or with different
surveyed coordinates under one name. There is no button for this in the viewer.

## Several recordings

```bash
for bag in recordings/*.mcap; do
  lio-sam-offline process "$bag" --config my.yaml --out "maps/$(basename "$bag" .mcap)" || echo "failed: $bag"
done
```
