# Command line

[Guide](README.md) · Before: [Files and export](files.md) · Next: [Troubleshooting](troubleshooting.md)

```text
lio-sam-offline info BAG (--sensor MODEL | --config PARAMS.yaml)
lio-sam-offline process BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER
lio-sam-offline sensors
lio-sam-offline settings MODEL --out PARAMS.yaml
lio-sam-viewer [MAP]
```

| Command | Does |
|---|---|
| `info` | Counts scans, IMU samples and GPS fixes. Quick way to check a recording and its settings |
| `process` | Builds a map into a new or empty folder. Shows progress |
| `sensors` | Lists the models |
| `settings` | Writes a model's settings to a file, for you to change |

- `BAG` is a `.mcap` file, or a bag folder holding exactly one.
- `MODEL` is a name from `sensors`, such as `livox/mid360`.
- `MAP` is a map folder, or a `.pcd` or `.ply` file.

**Stopping:** Ctrl+C ends `process` early and saves the map so far. A second Ctrl+C stops at once without saving.

**Exit codes:** 0 success, 1 error, 2 wrong usage, 130 stopped with Ctrl+C.

**Repeatable:** the same bag and settings give the same map every time, on any number of cores.

## Several recordings

```bash
for bag in recordings/*.mcap; do
  lio-sam-offline process "$bag" --config my.yaml --out "maps/$(basename "$bag" .mcap)" || echo "failed: $bag"
done
```
