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

`--bag` is optional and adds the comparison with GPS. `--units` is too: the report is in the map's [units](georeference.md#units),
metres or US survey feet, and says which.

## What is in it

| Part | Contains |
|---|---|
| Heading | Project, recording, coordinate system, units, method, and what placed the map on Earth: control points or GPS |
| Accuracy | Root mean square errors at control and check points, and the 95% figure |
| Landmarks used to place and correct the map | Every landmark that Adjust used, with its error before and after. "Before" is with the map only turned and shifted into place |
| Plan | The path, the points, and their errors as enlarged red lines |
| Trajectory | Times, length, extent, largest correction, [misclosure](settings.md#spreading-the-misclosure) measured, spread and left, comparison with GPS |
| Control points, check points | Surveyed coordinates and the differences ΔE, ΔN, ΔH for each |
| Landmarks seen more than once | How well the map agrees with itself |
| Remarks | Doubtful points, and long stretches without control |
| Path positions | Up to 50, evenly spread. **Export → Trajectory…** has all of them |

## Control points and check points
**Adjust map** bends the map to the control points, so their errors are always small and prove little. A **check point** is
surveyed too, but Adjust ignores it. Its error is a fair measure of the map.

Select a point in the Landmarks panel and click **Check only**. Do this for some of your points, spread over the area. The 95%
figure is calculated from check points only, following the NSSDA standard, which asks for at least 20 of them. With fewer,
the report says that it is an indication.

The report warns if a check point was used by the last Adjust, or if a surveyed point has not been used yet. **Adjust map** again
to put that right. Maps adjusted with version 0.1.0 do not record which points were used; the report assumes all control points were.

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
