# Example project

[Guide](README.md) · Before: [Step-by-step guide](step-by-step.md) · Next: [Install](install.md)

A small made-up survey to practise on, where the right answer is known. It is a street block with houses, trees, parked cars and
painted targets, scanned while walking once around it. Nothing in it is real, so you cannot break anything.

The example is a folder named `synthetic-survey-map`. It is 1.6 GB, so it does not come with the program: ask whoever gave you the
program for it. Without it, follow the [step-by-step guide](step-by-step.md) with a recording of your own.

## What is in the folder

| Item | What it is |
|---|---|
| `1-control-already-placed` | A map with large drift. Its control points are placed already |
| `2-place-them-yourself` | The same map with nothing placed |
| `3-recording` | A raw recording of the same street: Velodyne HDL-32E, IMU and GPS, 6 minutes, and its true path |
| `4-map-from-recording` | The map that Run makes from it, with the control points placed |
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
3. **View → Trajectory editor** (Ctrl+E) shows why. A pink dot is where the scan has a target, a green or cyan one is where it was
   surveyed, and the red line between them is the difference. Press Ctrl+E again to go back.
4. **Tools → Adjust map**
5. Look at the double houses again, and at the errors in the Landmarks table.
6. **File → Save map folder…** (Ctrl+S) and choose a new folder, such as `my-adjusted-map`.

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

**More practice:** import `landmarks-2-poles-and-corners.csv` as well, and place some of them. Click the middle of a pole's ring, or the
corner of a house. They count for x and y only, because from above you click the top while the height was surveyed on the ground. So
they cannot replace the targets.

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

**Check:** the path is as it was. Moving by hand is for what Adjust leaves over. More: [Edit single nodes](editing.md#edit-single-nodes).

## Exercise 5: From the recording to the map
1. **File → Import bag…**, choose `recording.mcap` in `3-recording`, and **Velodyne HDL-32E** as the lidar. The left panel shows 3536
   lidar scans, 70768 IMU samples and 353 GPS fixes.
2. **Tools → Run**. It takes a few minutes. To skip it, open `4-map-from-recording` and go to step 5.
3. **File → Save map folder…** and choose a new folder.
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

## Use it as a pattern for your own job
The landmark files show the format to use, one point per line. The last column is optional:

```text
name,x,y,z,use
CP1,436529.424,3352187.852,7.662,control
CK1,436587.649,3352218.914,8.449,check
LP1,436527.231,3352177.044,7.520,horizontal
```

Then work through the [step-by-step guide](step-by-step.md) with your own recording.
