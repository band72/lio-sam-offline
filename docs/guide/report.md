# Survey report

[Guide](README.md) · Before: [Georeferencing and LAS](georeference.md) · Next: [Files and export](files.md)

One page that states how the map was made and how accurate it is, for your client or your records.

## Make one
**Viewer:** **Export → Survey report…** Enter the project, client, surveyor and notes if you like. The report opens in your
browser. To make a PDF, print it from there.

**Command line:**

```bash
lio-sam-offline report maps/final --out report.html --bag survey.mcap --project "Dock 4" --surveyor "A. Person" --units us-survey-feet
```

`--bag` is optional and adds the comparison with GPS. `--reference flight.sbet` adds one with a
[reference trajectory](trajectory.md); the viewer adds the one that is loaded. `--units` is also optional: the report is in the map's [units](georeference.md#units),
meters or US survey feet, and says which.

## What is in it

| Part | Contains |
|---|---|
| Heading | Project, recording, coordinate system, units, method, whether the path was edited by hand, the fingerprint of the [audit trail](audit.md), and what placed the map on Earth: control points, a reference trajectory or GPS |
| Accuracy | Root mean square errors at control and check points, the 95% figure, and the statements of the ASPRS standard |
| Landmarks used to place and correct the map | Every landmark that Adjust used, with its error before and after. "Before" is with the map only turned and shifted into place. If the whole map was [moved to control](control-points.md#5-last-step-move-the-whole-map-to-control) last, also what is left at each point |
| Method of adjustment | How Adjust works, its fixed standard deviations, the numbers for this map and the [global test](methodology.md#global-test). For the whole method see [Method and mathematics](methodology.md) |
| Plan | The path, the points, and their errors as enlarged red lines |
| Path shift | How far Adjust moved each part of the path: figures, a graph, and two pictures with a colored line at each keyframe, one for all movement and one for heights. The same as [in the viewer](viewer.md#path-shift). Only for maps whose last correction of the path was Adjust |
| Trajectory | Times, length, extent, largest correction, [misclosure](settings.md#spreading-the-misclosure) measured, spread and left, comparison with GPS. If the points were [rebuilt from the recording](editing.md#rebuild-from-the-recording): how many scans were used and how far they were thinned. It also says if the path was changed afterward, so that they should be rebuilt again. Graphs of the height, the estimated accuracy and the difference from the reference |
| Control points, check points | Surveyed coordinates and the differences ΔE, ΔN, ΔH for each |
| [Trajectory errors at surveyed points](#trajectory-errors-at-surveyed-points) | The same differences each time the scanner passed a point: when, how far along the path, from how far away. With graphs |
| Landmarks seen more than once | How well the map agrees with itself |
| Remarks | Doubtful points, long stretches without control, and jumps or holes in the path |
| Path positions | Up to 50, evenly spread. **Export → Trajectory…** has all of them |

## Trajectory errors at surveyed points
Shows which parts of the path to trust. There is one line for each time that the scanner passed a surveyed point and you placed it in the map:

| Column | Meaning |
|---|---|
| Time, along path | When the point was scanned, and how far the scanner had traveled |
| Range | From the scanner to the point |
| ΔE, ΔN, ΔH | Where the map shows the point, minus where it was surveyed |
| Ahead, left | The same error seen in the direction of travel. Errors ahead often come from timing or few features along a corridor or road |

**Before Adjust** is the error of the path itself, with the map only turned and shifted into place. Adjust then pulls the map onto the
control points, so **after Adjust** only the check points are a fair test. A check point that helped to bend the path earlier is
marked as not independent. If the path was corrected to a [reference](trajectory.md#correct-the-path-to-it) first, the report says that these are the errors left after that.

If the horizontal or the height error keeps growing from point to point, the report names the stretch. That is how drift looks, and
more control points help most there. It takes 5 points in a row to say so, or 6 of 30, as fewer often grow by chance. So no such
line does not mean that there is no drift.

A point that was passed twice has a line for each pass. The table of control points shows their average, which can hide two
errors in opposite directions.

The errors include how exactly you picked each point in the map: zoom in when you place them.

**As a table for Excel:** **Export → Errors at surveyed points…**, or `--point-errors errors.csv` with the `report` command. `shaped_path`
says whether the point helped to bend the path; `before_dx`, `before_dy` and `before_dz` are the errors before Adjust; `time` is the
recording's time.

## Control points and check points
**Adjust map** bends the map to the control points, so their errors are always small and prove little. A **check point** is
surveyed too, but Adjust ignores it. Its error is a fair measure of the map.

Select a point in the Landmarks panel and click **Check only**. Do this for some of your points, spread over the area. The 95%
figure is calculated from check points only, following the NSSDA standard, which asks for at least 20 of them. With fewer,
the report says that it is an indication. If easting and northing are not equally good, it uses the standard's
[formula for that](methodology.md#8-stating-the-accuracy).

A control point that corrects [only horizontally or only the height](control-points.md#horizontal-vertical-or-both) is listed as
such. Its other error is still shown in the point's own line, but it is not counted in the totals and graphs.

If the points were [rebuilt](editing.md#rebuild-from-the-recording), the report names the check points that were marked before that.
Their errors stay with the keyframes that saw them, so they test the path, not the rebuilt points. A point with marks from both
before and after is named too: remove it and place it again to test the rebuilt points.

### ASPRS statements
The report also states the accuracy in the words of the *ASPRS Positional Accuracy Standards for Digital Geospatial Data*, Edition 2,
Version 2 (2024), as horizontal, vertical and 3D root mean square errors in centimeters. That standard asks for:

- **At least 30 check points,** spread over the area. With fewer, the report uses the wording that the standard prescribes for that.
- **The accuracy of the check points' own survey** as part of the result. Enter it with the project details, or give
  `--survey-accuracy 0.010,0.015`: horizontal and height, in meters. Better than half of what you expect of the map is a good rule.
- **No systematic error left.** The report warns if the check points are all off in the same direction.
- **No blunders.** If a check point is off by more than three times the root mean square error, the report names it and makes no
  ASPRS statement. With fewer than ten points no error can be that large, so more than six times that of the others counts too. Find
  out why first: a mistake in its survey, its name or its place in the map, or a real fault of the map.

The vertical statement is for open, hard ground; put your check points for heights there, preferably 3 m or more from walls and poles. The report states what was measured. Whether that is
enough for your project is for you, or a licensed surveyor, to decide.

The report warns if a check point was used by the last Adjust, or if a surveyed point has not been used yet. **Adjust map** again
to put that right.

That does not help once you have edited the path, or corrected it to a reference, after the point was used: Adjust then starts from a
path that the point has already bent. The map remembers such points by name and by coordinates. The report names them, and states no
accuracy at 95% and none for ASPRS. Choose your check points before you start, or go back to the map as it was before.

It is the same for points that the map was shifted and turned onto. Adjusting to at least two other control points, or
moving the whole map onto them, puts that right.

Maps adjusted with version 0.1.0 do not record which points were used; the report assumes all control points were.

## Adjust and run again
Nothing is final until you are satisfied:

1. Look at the errors, in the table or the report.
2. Change something:
   - a coordinate, with **Edit…**
   - which points count, with **Check only**
   - a point placed badly: **Remove** it and place it again
   - the [path](editing.md)
3. **Adjust map** again. It starts from the path before the last adjustment, so a mistake you have corrected leaves no trace.
   This also works for a map that you saved and opened later.
4. To try other SLAM settings, change them in **Settings…** and **Run** again. The landmarks are kept and find their
   places in the new map; then press **Adjust map**. Check their positions if the new path is very different. GPS
   georeferencing has to be done again.

On the command line, edit the coordinates in a CSV file, then:

```bash
lio-sam-offline adjust maps/run1 --control points.csv --out maps/run1-adjusted
```

`maps/run1` must have the points placed already, which is done in the viewer.
