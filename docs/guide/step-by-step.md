# Step-by-step guide

[Guide](README.md) · Next: [Example project](example-project.md)

From a recording to a finished survey map with a report, in the order in which to do it. Each step says what to click, and how to
see that it worked. In the program, open this guide with **Help → Step-by-step guide**, or press **F1**.
To practice first, use the [example project](example-project.md).

| You have | Do these steps |
|---|---|
| Only a recording | 1 to 5, then 13 |
| A recording with GPS | 1 to 6, then 12 and 13 |
| A post-processed GNSS/INS trajectory | 1 to 5, 7, then 12 and 13 |
| Surveyed control points | 1 to 5, 8 to 13. Steps 6 and 7 as well if you have what they need |

## Step 1: Prepare
1. No recording yet, but an Ouster lidar? Connect it and choose **File → Record from Ouster…** See
   [Recording an Ouster](recordings.md#recording-an-ouster). Then go on with step 3.
2. Put the recording on this computer: a `.bag`, `.db3` or `.mcap` file, or a folder with all its parts. More: [Recordings](recordings.md).
3. Find out **which lidar** made it, and **how the IMU was mounted** on it.
4. If there are surveyed points, put them in a CSV file, one point per line, as below.
5. Write down their **coordinate system**, their **unit** (meters or US survey feet) and their **height system**.
6. Decide now which points will be **check points**. They only measure the accuracy and never correct the map. Choose some spread
   over the area, and leave at least five others as control points along the whole path.

The surveyed points, with easting as x and northing as y:

```text
name,x,y,z
CP1,382145.120,4971022.340,212.450
CP2,382201.875,4971050.112,212.610
```

**Check:** you know the lidar model, the coordinate system and the unit. A mistake in one of these is the most common cause of trouble.

## Step 2: Import the recording
1. **File → Import bag…** and choose the recording. For a split one, choose any part.
2. Choose the lidar that recorded it.
3. Wait until the left panel, under **Bag**, shows the number of lidar scans, IMU samples and GPS fixes.

**Check:** there are about 10 scans for each second, and 100 to 500 IMU samples. If one of them is 0, see [Troubleshooting](troubleshooting.md).

## Step 3: Check the settings
1. **Settings…**, on the menu bar
2. On the **IMU** tab, compare the picture with how your IMU is mounted. [Sensors](sensors.md#how-the-imu-is-mounted) explains it.
3. Leave the rest as it is for the first run. For narrow or indoor places, see [What to change first](settings.md#what-to-change-first).
4. If the recording ended exactly where it started, you may turn on **Force closure**. See [Forcing the closure](settings.md#forcing-the-closure).
5. Click **OK**.

**Check:** no problem is named at the bottom of the window. A wrong IMU mounting is the most common reason for a bad map.

## Step 4: Run, and look at the map
1. **Tools → Run.** The map grows on the screen. **Stop** ends early and keeps the map so far.
2. When it has finished, choose **View → Top (2D)**. In the Display panel, tick **Show only heights** to hide roofs and trees.
3. Look at places that the path passed more than once.
4. Choose **View → Side** to look for drift in height.
5. Open the **Checks** tab of the Trajectory panel. Click a line to go to that place.

**Check:** walls are thin and straight, and not doubled. If the map falls apart or bends, go back to step 3. No later step repairs a bad
run. See [The map is wrong](troubleshooting.md#the-map-is-wrong).

## Step 5: Save
1. **Save map**, at the right end of the menu bar (Ctrl+S)
2. Type a name for its folder, such as `job-raw`.

Until you save, the map is only in memory. Later, **Save map** saves to the same folder and keeps one version back. After each
important step, use **File → Save map as…** instead, to keep them all:
`job-raw`, `job-adjusted`, `job-final`. You can go back to any of them with **File → Open map → Map folder…**

**Check:** the message at the bottom says where the map was saved.

## Step 6: Georeference with GPS
*Only if the recording has GPS. If you have control points, this step is optional: they place the map as well.*

1. **Tools → Georeference…**
2. Choose the **coordinate system**, the same as that of your control points. **Automatic** takes the UTM zone.
3. Choose the **units**.
4. Enter the **antenna from lidar**: how far the GPS antenna is from the lidar, along the lidar's axes. Without it, heights are off by
   that much.
5. Click **OK**.

**Check:** the message at the bottom says how well the path fits GPS. This only shifts and turns the map; it removes no drift. Heights are
above the ellipsoid, not above sea level. More: [Georeferencing](georeference.md).

## Step 7: Correct the path to a better trajectory
*Only if you have a trajectory that is clearly more accurate than the map, such as post-processed GNSS/INS. Do not do this with plain GPS.*

1. **File → Import → Reference trajectory…** and choose the file, such as SBET.
2. Check its coordinate system, its clock, and where its point sits, measured from the lidar.
3. Look at the graph **Off the reference**. The difference should change slowly, without jumps.
4. **Tools → Correct path to the reference…** Use the accuracy in the file, or enter the real one. A number that is too small bends the map to errors.
5. Save to a new folder.

**Check:** the message says how many positions were left out. More: [Trajectory](trajectory.md#correct-the-path-to-it).

## Step 8: Place the surveyed points
1. **File → Import → Surveyed points…** and choose the CSV file, its coordinate system and its units. The points appear in the
   Landmarks table, not yet placed in the map.
2. **Edit → Place landmark.** The view changes to Top the first time.
3. Zoom in on the first point and click it in the map. Near a building corner or a pole a marker shows that the click will go exactly
   to its corner or center. **F3** turns that off.
4. Choose its name from the list, and click **OK**.
5. If the path passes the point again, place it there too, under the same name.
6. Repeat this for every point.
7. Select each **check point** in the table and click **Check only**. Do this **before** step 9.
8. If the height of a point is uncertain, untick **V**. If only its height is good, untick **H**.

**Check:** every point is placed, and the list under the table does not name long parts of the path without control. More:
[Control points](control-points.md).

## Step 9: Adjust the map
1. **Tools → Adjust map.** It shifts, turns and then bends the path to the control points. Check points are ignored.
2. Look at the errors in the table, first those of the check points.
3. Is one point much worse than the others, or does the list say "Check CP3"? Look for a typing mistake, or a point placed on the wrong object.
   Correct it, and adjust again. As long as you have not edited the path, each time starts from the path before the last adjustment.
4. Save to a new folder.

**Check:** the check points are about as good as you need. The errors of control points are always small and prove nothing.

## Step 10: Edit what is left
*Only if a part of the path is still visibly wrong, or should be removed.*

1. **Edit → Select stretch**, then click the path at both ends of that part.
2. Drag the handles in the map until the walls line up, or type the amounts under **Edit path** and click **Move**.
3. To remove a part, such as the start among moving people: **Edit → Delete stretch**.
4. **Edit → Undo** (Ctrl+Z) goes back one step.

**Check:** the walls line up, and there is no jump at the ends of the part. More: [Editing the path](editing.md).

> Do this with care. Once the path has been edited, control points that had already bent it can no longer become independent check points.

## Step 11: Move the whole map to control
*The last step, after all editing and correcting.*

1. **Tools → Last step: move whole map to control.** It shifts and turns the finished map as a whole onto the control points. It does not
   bend it.
2. Read the message at the bottom: how far the map moved, and what is left at the points.
3. Look at the errors in the table.

**Check:** what is left is as small as you need. If not, a point is wrong, or the shape of the map is: go back to step 9. Do not adjust
again after this step unless you want to bend the path again. More:
[Move the whole map to control](control-points.md#5-last-step-move-the-whole-map-to-control).

## Step 12: Write the survey report
1. **Export → Survey report…**
2. Enter the project, client, surveyor and notes, and the accuracy of the check points' own survey.
3. Choose where to save it. The report opens in your browser; print it from there to make a PDF.

**Check:** read the warnings in the report. It says so if check points are not independent, or if there are too few of them for a statement of
accuracy. More: [Survey report](report.md).

## Step 13: Save and export
For a denser map, first [rebuild it from the recording](editing.md#rebuild-from-the-recording) along the corrected path.

1. **File → Save map as…**, to a new folder such as `job-final`.
2. **Export → Map…** for the points: LAS for survey software, PLY or PCD for others. You can leave out elevations.
3. **Export → Trajectory…** for the path: CSV, SBET, DXF, KML, GeoJSON or TUM.
4. **Export → Landmarks…** and **Errors at surveyed points…** for the points and their errors as tables.

**Check:** open the LAS file in your survey software together with the control points. They should lie on their objects. If the
map is in the wrong place or too large, the unit or the coordinate system is wrong. More: [Files and export](files.md).

## When something goes wrong
| What you see | Go to |
|---|---|
| A menu line is gray | It needs something that is not there yet: most often a map, a selection, or the imported bag. See [Troubleshooting](troubleshooting.md) |
| The map breaks apart or bends | Step 3: the IMU mounting |
| The same wall appears twice | Step 8: place a landmark on both visits, then step 9 |
| Errors of hundreds of meters after adjusting | Step 8: import the points again in the right unit and coordinate system |
| Heights are tens of meters off | GPS and most trajectories give heights above the ellipsoid. Use control points with heights in your own system |
| You want to go back | **Edit → Undo**, or **Edit → Reset to the map as opened**, or open the folder of an earlier step |
