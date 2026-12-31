# Example project

[Guide](README.md) · Before: [Step-by-step guide](step-by-step.md) · Next: [Install](install.md)

A small made-up survey to practise on, where the right answer is known. It is a street block with houses, trees, parked cars and
painted targets, scanned while walking once around it. Nothing in it is real, so you cannot break anything.

The example is a folder named `synthetic-survey-map`. It is about 3.5 GB, so it does not come with the program: ask whoever gave you the
program for it. Without it, follow the [step-by-step guide](step-by-step.md) with a recording of your own.

## What is in the folder

| Item | What it is |
|---|---|
| `1-control-already-placed` | A map with large drift. Its control points are placed already |
| `2-place-them-yourself` | The same map with nothing placed |
| `3-recording` | A raw recording of the same street: Velodyne HDL-32E, IMU and GPS, 6 minutes, and its true path |
| `4-map-from-recording` | The map that Run makes from it, with the control points placed |
| `5-accurate-recording` | A second recording of the street, from a more accurate simulated scanner, with its settings file and true path |
| `6-accurate-map-control-placed` | The map made from that recording, with the control points placed |
| `7-accurate-map-adjusted` | The same after Adjust map, with its survey report, LAS file and audit trail: a finished job |
| `landmarks-1-targets.csv` | 8 control points (CP1 to CP8) and 3 check points (CK1 to CK3): painted targets on the ground |
| `landmarks-2-poles-and-corners.csv` | 6 light poles (LP) and 8 house corners (HC), for x and y only |
| `control-points.csv` | The same as `landmarks-1-targets.csv` |
| `true-trajectory.csv` | The true path of maps 1 and 2, to compare with |

**Wherever the program asks,** the coordinate system is **WGS 84 / UTM zone 17N (EPSG:32617)** and the units are **metres**.

## Exercise 1: Adjust a map to its control points
*5 minutes. Start here.*

1. **File → Open map → Map folder…** and choose `1-control-already-placed`.
2. **View → Top (2D)**. Some houses along the lower street are there twice: the path passed them at the start and again at the end, and
   had drifted by metres in between.
3. **View → Trajectory editor** (Ctrl+E) shows why. A pink dot is where the scan has a target, a green or violet one is where it was
   surveyed, and the red line between them is the difference. Press Ctrl+E again to go back.
4. **Tools → Adjust map**
5. Look at the double houses again, and at the errors in the Landmarks table.
6. **File → Save map as…** (Ctrl+Shift+S) and name a new folder, such as `my-adjusted-map`.

**Check:** the message says that the path moved by up to 4.52 m, and the houses are there once.

| | Before, only shifted and turned into place | After |
|---|---|---|
| Control points | 0.13 to 2.5 m | 0.01 m or less |
| Check points CK1, CK2, CK3 | 0.4 to 1.7 m | 0.061, 0.075 and 0.019 m |

The check points are the honest result, because Adjust did not use them.

## Exercise 2: Place the points yourself
1. Open `2-place-them-yourself`, and choose **View → Top (2D)**.
2. In the Display panel, set **Color by** to **Intensity**. The targets are squares of 1 m, half of them bright.
3. **File → Import → Surveyed points…** and choose `landmarks-1-targets.csv`. The points appear in the table, not yet placed.
4. **Edit → Place landmark**, zoom in on a target, and click its middle, where the bright squares touch.
5. Choose its name from the list. The plan below shows which is which.
6. Do this for all 11. The path passes **CP1 twice**, so it shows as two targets some metres apart. Place both under the same name.
7. **Tools → Adjust map**

![Plan of the targets along the path](../images/example-targets.png)

**Check:** the errors are close to those of exercise 1. If one point is much worse, it has the wrong name: **Edit → Undo**, or select it in
the table and place it again.

**More practice:** import `landmarks-2-poles-and-corners.csv` as well, and place some of them. Point near a pole's ring or
the corner of a house, and click when the marker says "Centre" or "Corner". The file uses them for x and y only.

## Exercise 3: Compare with the true path
On a real job you never have this, so use it to learn what the check points tell you.

1. Open or keep the adjusted map of exercise 1 or 2.
2. **File → Import → Reference trajectory…** and choose `true-trajectory.csv` from the main folder.
3. In the Trajectory panel, choose the graph **Off the reference**.

**Check:** the adjusted path of exercise 1 is typically 0.04 m from the true one, and nowhere more than about 0.17 m. The check points
said the same without knowing the truth.

## Exercise 4: Move single nodes
1. With a map open, choose **View → Trajectory editor**.
2. Zoom in until the dots on the path are apart, and drag one. Its neighbours follow over the length of **Blend**.
3. **Edit → Undo** puts it back.
4. Set **Blend** to 0 and drag again. Only that node moves, which leaves a kink, and the map points of its scan move with it. Undo that
   too.

To try **Insert node**, do this in `6-accurate-map-control-placed`: maps 1 and 2 did not record their scans, so they have no ticks.

**Check:** the path is as it was. Moving by hand is for what Adjust leaves over. More: [Edit single nodes](editing.md#edit-single-nodes).

## Exercise 5: From the recording to the map
1. **File → Import bag…**, choose `recording.mcap` in `3-recording`, and **Velodyne HDL-32E** as the lidar. The left panel shows 3536
   lidar scans, 70768 IMU samples and 353 GPS fixes.
2. **Tools → Run**. It takes a few minutes. To skip it, open `4-map-from-recording` and go to step 5.
3. **File → Save map as…** and name a new folder.
4. Place the targets as in exercise 2. In this map they are coarser: two small bright spots that touch at a corner.
5. **Tools → Adjust map**
6. To compare it, use the `true-trajectory.csv` in `3-recording`, not the one in the main folder.

**Check:** the path had drifted much less this time, so Adjust moves it by some decimetres. The control points end within about 0.03 m, the
check points within about 0.1 m, and the typical height error of the path falls from 0.13 to 0.02 m. Your clicks change these numbers a little.

The simulated scanner measures every distance 0.3% too long. That is why there is something left to correct although the loop closed.

## Exercise 6: Finish the job
1. **Tools → Last step: move whole map to control**. After Adjust it should change next to nothing.
2. **Export → Control and lead lines…** draws the control points, their ties to the path and the differences for CAD.
3. **Export → Survey report…** writes the accuracy at the check points. With only three of them the report warns that they are too few.
4. **Export → Map…** writes the points as LAS for your survey software. Import a landmark file there too: the points should lie on the targets.

## Exercise 7: A recording with its own settings
1. **File → Import bag…** and choose `recording.mcap` in `5-accurate-recording`.
2. In the list of lidars, choose **Other: use a settings file…**, and then `settings.yaml` in the same folder.
3. **Tools → Run**. It takes a few minutes. To skip it, go to exercise 8, which starts from a map already made.

**Check:** the run maps 3536 scans into about 400 positions, and says that the loop is closed.

Your map is less accurate than the ready-made `6-accurate-map-control-placed`. This recording was apparently simulated with each
scan taken from one spot, while the program allows for the scanner moving during a scan, as a real one does.

## Exercise 8: A better scanner
1. Open `6-accurate-map-control-placed`.
2. **Tools → Adjust map**
3. **File → Import → Reference trajectory…** and choose `true-trajectory.csv` in `5-accurate-recording`, not one of the others.
4. **File → Save map as…** and name a new folder.

**Check:** the path moves by up to 0.23 m, far less than the 4.52 m of exercise 1.

| | Before, only shifted and turned into place | After |
|---|---|---|
| Control points | 0.005 to 0.22 m | 0.002 m or less |
| Check points CK1, CK2, CK3 | | 0.017, 0.021 and 0.041 m |

The adjusted path is typically 0.01 m from the true one, in position and in height, and nowhere more than about 0.06 m.

## Exercise 9: Look through a finished job
`7-accurate-map-adjusted` is the result of exercise 8, with what you would hand over. Open the files, and compare yours with them.

1. Open the folder as a map. The Landmarks table shows the error left at each point.
2. Open `survey-report.html` in a web browser. Find the accuracy at the check points, and the warning that three of them are too few.
3. **Tools → Audit trail…** lists what was done to the map. More: [Audit trail](audit.md).
4. `map.las` holds the points, for your survey software.

**Check:** the report gives an RMSE of 0.027 m horizontal and 0.008 m in height at the check points.

## Use it as a pattern for your own job
The landmark files show the format to use, one point per line. The last column is optional:

```text
name,x,y,z,use
CP1,436529.424,3352187.852,7.662,control
CK1,436587.649,3352218.914,8.449,check
LP1,436527.231,3352177.044,7.520,horizontal
```

Then work through the [step-by-step guide](step-by-step.md) with your own recording.
