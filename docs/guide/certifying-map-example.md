# Example: certifying a map

[Guide](README.md) · [Checking automatically](certifying-map.md)

A complete made-up submittal that **meets its target**, to see how the check works before using it on your own survey. About five
minutes. Nothing in it is real, and nothing you do changes it.

The example is a folder named `certifying-map-example`, about 40 MB. It does not come with the program: ask whoever gave you the
program for it. Its `submittal` folder is what a surveyor would hand in.

![The map from above with control points in green on five building corners, and check points in pink on other corners and poles](../images/certifying-map-example.png)

## What is handed in

| Item | File in `submittal` |
|---|---|
| Control and check points | `control-points.csv`: 5 control and 34 check points on building corners and poles |
| 3D edges and lines | `edges-and-lines.ply` |
| Imagery | `imagery`: two pictures drawn from the point cloud |
| Adjusted trajectory | `trajectory-adjusted.csv` |
| Trajectory before adjustment | `trajectory-before.csv` |
| Point cloud | `cloud.las` |
| Survey report | `survey-report.html` |
| Audit trail | `map/audit-trail.csv` |
| Datum and metadata statement | `datum-and-metadata.txt` |
| Certification | `certification.txt`, a placeholder: nobody has signed anything |

The folder also holds the `map` itself, which the accuracy is worked out from, and `certifying-map.yaml` with the targets: 5 cm
horizontal and 5 cm vertical (RMSE), with check points surveyed to 0.5 cm.

## Run it
1. Start the viewer and choose **Tools → Certifying map…**.
2. As the folder of submittals, choose `certifying-map-example/submittal`.
3. For the results, make a new folder, such as `my-results`, and choose it. The summary opens in your web browser.

Or on the command line, in the `certifying-map-example` folder:

```
lio-sam-offline certifying-map submittal --out my-results
```

## Check what you got

| | Horizontal | Vertical |
|---|---|---|
| Result | **meets the target** | |
| Check points | 34 | 34 |
| RMSE | 0.6 cm | 2.6 cm |
| ASPRS accuracy class | 1 cm | 3 cm |
| NSSDA, 95% confidence | 1.0 cm | 5.1 cm |
| Required items missing | none | |

In `my-results/submittal`, open `board-report.html`. It lists **one deficiency**: the check points are off in the same direction,
on average 1.4 cm low. The map still meets its target, but a reviewer should ask why: with a real survey, look for another height
system or a wrong antenna height. A passing result does not mean there is nothing to read.

## Try making it fail
Copy the `submittal` folder first, and change the copy. Use a new results folder each time.

| Change | What the report says |
|---|---|
| In `certifying-map.yaml`, set `target_vertical_cm: 2` | **does not meet the target**, and which points are worst: CK7, CK11 and CK31 |
| Delete `datum-and-metadata.txt` | The item is listed as missing |
| In `control-points.csv`, raise the height (`z`) of one check point by 0.5 | **does not meet the target**: the point differs from the coordinates in the map, and is far beyond the others |
| Delete all but three `check` lines in `control-points.csv` | Nothing changes: the points are also marked in the map |

## Your own survey
Put your files in a folder under [the names listed here](certifying-map.md#the-folder). Two things decide whether the result can
be trusted: check points that took **no part** in Adjust, and at least 30 of them (NSSDA asks for 20), spread over the whole site.
