# Checking submittals automatically

Point the program at a folder of [submittals](submittals.md). For each it reports what is there, what accuracy the map meets,
where it falls short and what to do about it.

In the viewer: **Tools → Certifying map…**, then choose the folder of submittals and a new or empty folder for the results.
On the command line:

```
lio-sam-offline certifying-map FOLDER --out RESULTS
```

Nothing in the folder of submittals is changed. To try it first, follow the
[example](certifying-map-example.md).

The report also says when a control file could not be read, when two disagree, when the map was changed outside the program,
and which maps of the submittal were not checked. The columns of a control file are name, easting, northing, height, in that
order.

## The folder

Give it either one submittal, or a folder with one folder for each. A submittal holds a map folder (itself, or a folder in it)
and the files that are handed in with it. Of several maps the adjusted one is checked, and the report says which.

Name the files so that they are found:

| Item | File |
|---|---|
| Control and check points | A CSV with `name,x,y,z,use`; `use` is control or check |
| 3D edges and lines | A `.ply` with line segments (`element edge`) |
| Imagery | Pictures in a folder called `imagery` or `images` |
| Adjusted trajectory | A CSV with `trajectory` and `adjusted` in its name |
| Trajectory before adjustment | A CSV with `before` in its name |
| Point cloud | `.las` or `.laz` |
| Survey report | `.pdf` or `.html` with `report` in its name |
| Audit trail | `audit-trail.csv`, in the map folder |
| Datum and metadata statement | A file whose name starts with `datum` or `metadata` |
| Certification | A file whose name starts with `certification` |

Imagery, statements and certifications are only looked for, not judged. A submitted drawing is not opened, nor is a LAS when there
is a map folder.

## A LAS or LAZ from another maker
A submittal does not need a map from this program. Without a map folder, its `.las` and `.laz` files are checked, all together,
also tiles in a folder of their own. Give it the cloud, a CSV of control and check points, and a `certifying-map.yaml`.

| | How it is measured |
|---|---|
| Height | The ground around each surveyed point, within 1 or 2 m: the points the file calls ground. Where it calls none ground, the lowest surface, unless that is over 1 m above the low ground around |
| x and y | Only at the points that `corners_and_poles` lists: the building corner or pole within 0.5 m |
| Coordinates of the CSV | Taken to be in the file's own units. It must be the file's coordinate system and height system |

```yaml
corners_and_poles: [CK1, CK2, CK7]   # or: all
height_unit: us_survey_foot          # m, ft or us_survey_foot; only for a file that does not state it
```

**What a pass needs.** Without any one of these the result is **not verified**, unless something misses the target:

- At least 20 check points with a measured height. Check points surveyed within 1 m of each other count as one, judged by the worst height and the worst position among them.
- Check points spread over the site: not all within a third of the cloud's width and length.
- Every listed check point's corner or pole found within 0.5 m.
- The unit of the heights: stated by the file or by `height_unit`, unless x and y are in metres.
- Files that agree: where their ground differs by more than 5 cm, the point is not measured.
- Every control file readable.

**Also:**

- **Survey check points on open, even ground.** Without ground around it on three sides, a point is not measured.
- **Horizontal accuracy needs 20 check points at listed corners or poles.** With fewer, the result ends in **(height only)** and no
  horizontal class is stated. A horizontal miss still counts. Aerial scans rarely show corners.
- **A point given both as control and as check point is control**, whatever the files are called.
- **Independence is not verified.** Nothing in a LAS or LAZ file shows that the check points were not used to adjust it, and the
  report and summary say so. Ask the submitter for a signed statement.
- A LAS saved by this program does not state the unit of its heights: in feet, give `height_unit`.
- On steep ground that the file does not call ground (more than about 1 in 5), points may go unmeasured.
- Files in longitude and latitude cannot be checked. Edges and lines, paths and a survey report are not made from a cloud.
- The [example](certifying-map-example.md)'s `cloud.las`, checked without its map and with `corners_and_poles: all`, gives
  0.8 cm horizontal and 2.8 cm vertical; with the map, 0.6 and 2.6.

## Certifying a part of a site

A site often has an area of interest. Put `approved-area.csv` in the submittal folder, beside `certifying-map.yaml`, and only
that part is judged.

**Draw it in the viewer:** open the map or cloud, **Tools → Approved area**, and click its corners in the top view. The outline is
dotted. **Save…** writes the file. Or write it yourself, in the units of the control files:

```
x,y
436470,3352155
436530,3352155
436530,3352205
436470,3352205
```

- Only check points inside count. Those outside are listed with their errors.
- A pass needs at least 20 check points inside, with heights (and x and y) for the targets set. They must reach across at least a
  third of the outline's width and of its length.
- A pass needs the scan to reach two thirds of the outline.
- Points left out are counted at the top of the report, with the largest error among them.
- A pass is refused if the outline is **cut around** bad points: a check point outside, within 3 m of a side and within the
  outline's overall span, whose error is over twice a target.
- The report says **Certified only within the outline**, gives its size and share of the ground the scan reached, and draws a plan with the outline
  dotted. The summary says **within the approved area only**.
- A file that cannot be used (fewer than 3 corners, sides that cross, not numbers) stops a pass.
- Whoever draws the outline chooses what is certified: check that it is the area you meant.

## Settings for a submittal

A file called `certifying-map.yaml` in the submittal is optional. All lines in it are optional too.

```yaml
project: Elm Street
surveyor: J. Smith
target_horizontal_cm: 5     # the ASPRS accuracy class asked for (RMSE)
target_vertical_cm: 3
survey_horizontal_cm: 1     # how accurately the check points were surveyed
survey_vertical_cm: 1.5
```

For LAS and LAZ files there are two more lines, `corners_and_poles` and `height_unit`, [above](#a-las-or-laz-from-another-maker).

## What is checked

The accuracy is worked out again from the map, by
**ASPRS Positional Accuracy Standards, Edition 2, Version 2 (2024)** and **NSSDA**:

- Only check points that played no part in shaping or placing the path count.
- A mark is recognised by where it was surveyed (within 5 cm), so a control point under another name is still a control point,
  and each mark is counted once.
- The map is measured against the coordinates in the submitted CSV, and a difference from those in the map is reported.
- A surveyed point that is not marked in the map is looked for as a building corner or pole within 0.5 m, and listed as found
  automatically.

| Result | Meaning |
|---|---|
| Meets the target | Each target given is met by the RMSE, with the survey's own error included |
| Does not meet the target | One is not |
| Measured; no target given | The accuracy is stated, and there was nothing to compare it with |
| Not verified | No independent check points, a check point that could not be found, no survey coordinates, or an error too far beyond the others to state a class |
| Failed | The map or point cloud could not be opened |

ASPRS asks for 30 check points and NSSDA for 20. With fewer than 30, the report says so. **A pass needs at least 20:**
with fewer the result is **not verified**. For a map, all 20 need a height if a vertical target is set, and x and y if a
horizontal target is set.

## What comes out

In the results folder: `summary.html` and `summary.csv`, and a folder for each submittal with:

| File | Holds |
|---|---|
| `board-report.html` | The result, the deficiencies with recommendations, and what was missing |
| `edges-and-lines.ply` | 3D lines for measuring: wall feet and tops, corners, poles, and a 0.5 m grid on scanned walls, in full coordinates |
| `edge-points.ply` | The points that LIO-SAM took as edges |
| `survey-report.html` | The [survey report](report.md) |
| `trajectory-adjusted.csv`, `trajectory-before.csv` | The path, and as it was before adjustment |
| `cloud.las` | The points |

These are made from the map for the review. They are not counted as handed in.

The lines come from what stands 0.5 to 2.5 m above the ground. They are only what the points support: a wall that was not
scanned has no line, parked vehicles and the like may get some, and the top of a wall is where its scan ends, which need not be
the roof. Look at them over the points before relying on them: open the map, then
[Tools → Edges and lines](viewer.md#edges-and-lines).
