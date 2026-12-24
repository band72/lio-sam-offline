# Command line

[Guide](README.md) · Before: [Files and export](files.md) · Next: [Troubleshooting](troubleshooting.md)

```text
lio-sam-offline info BAG (--sensor MODEL | --config PARAMS.yaml)
lio-sam-offline process BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER [--units UNITS]
lio-sam-offline georeference MAP BAG --out FOLDER [--epsg CODE] [--antenna X,Y,Z] [--gps-topic TOPIC] [--units UNITS]
lio-sam-offline adjust MAP --out FOLDER [--control POINTS.csv] [--epsg CODE] [--units UNITS]
lio-sam-offline report MAP --out REPORT.html [--bag BAG] [--antenna X,Y,Z] [--gps-topic TOPIC]
                       [--project TEXT] [--client TEXT] [--surveyor TEXT] [--notes TEXT] [--units UNITS]
lio-sam-offline export MAP --out FILE [--epsg CODE] [--only-z LOW,HIGH] [--without-z LOW,HIGH] [--units UNITS]
lio-sam-offline systems TEXT
lio-sam-offline sensors
lio-sam-offline settings MODEL --out PARAMS.yaml
lio-sam-viewer [MAP]
```

| Command | Does |
|---|---|
| `info` | Counts scans, IMU samples and GPS fixes. Quick way to check a recording and its settings |
| `process` | Builds a map into a new or empty folder. Shows progress |
| `georeference` | Puts a map in real coordinates with [GPS](georeference.md) |
| `adjust` | Adjusts to the landmarks in the map folder; `--control` replaces their surveyed coordinates, read in `--epsg` and `--units` |
| `report` | Writes the [survey report](report.md) |
| `export` | Writes the map as `.las`, `.ply` or `.pcd`, or the path as `.csv` |
| `systems` | Lists coordinate systems by name, place or code, such as `systems texas` |
| `sensors` | Lists the models |
| `settings` | Writes a model's settings to a file, for you to change |

- `BAG` is a `.mcap`, `.db3` or `.bag` file, or a folder with one [recording](recordings.md), which may be split into parts.
- `MODEL` is a name from `sensors`, such as `livox/mid360`.
- `UNITS` is `metres`, `us-survey-feet` or `system`, for [what comes out](georeference.md#units). Kept in the map folder.
- `MAP` is a map folder, or a `.pcd` or `.ply` file.

**Stopping:** Ctrl+C ends `process` early and saves the map so far. A second Ctrl+C stops at once without saving.

**Exit codes:** 0 success, 1 error, 2 wrong usage, 130 stopped with Ctrl+C.

**Repeatable:** the same bag and settings give the same map every time, on any number of cores.

## From recording to LAS

```bash
lio-sam-offline process survey.mcap --sensor velodyne/vlp16 --out maps/raw
lio-sam-offline georeference maps/raw survey.mcap --out maps/utm
lio-sam-offline report maps/utm --bag survey.mcap --out report.html
lio-sam-offline export maps/utm --out map.las
```

Each step writes a new folder or file and leaves its input as it was.

### Only some elevations
```bash
lio-sam-offline export maps/utm --out floor1.las --only-z 10,13.5
lio-sam-offline export maps/utm --out no-ceiling.las --without-z 12.8,13.2
lio-sam-offline export maps/utm --out below-20m.las --only-z ,20
```
In the map's coordinates and units. Leave out a number for no limit on that side. Both options can be used together. See
[Files and export](files.md#only-some-elevations).

## Several recordings

```bash
for bag in recordings/*.mcap; do
  lio-sam-offline process "$bag" --config my.yaml --out "maps/$(basename "$bag" .mcap)" || echo "failed: $bag"
done
```
