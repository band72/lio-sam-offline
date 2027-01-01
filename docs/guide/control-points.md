# Control points

[Guide](README.md) · Before: [Trajectory](trajectory.md) · Next: [Georeferencing and LAS](georeference.md)

A landmark is a point in the map that you can recognize. With surveyed coordinates it is a control point, and **Adjust map** bends
the whole path so that the map meets those coordinates.

## 1. Prepare the coordinates
A CSV file, one point per line, in meters or US survey feet:

```text
name,x,y,z
CP1,382145.120,4971022.340,212.450
CP2,382201.875,4971050.112,212.610
CP3,382260.430,4971011.905
```

- x is easting and y is northing. Use a projected system such as UTM, not latitude and longitude.
- Leave out z if the height is not known, as for CP3.
- A fifth column may say what the point is for: `control`, `horizontal` (only x and y), `vertical` (only the height), or `check`
  (not used to adjust). Without it, all points in the file are full control points, whatever they were in the map.
- The heading line is optional. Names cannot contain commas or quotes, or appear twice.

## 2. Bring them in
Click **Import CSV…** in the Landmarks panel and choose the file, then its **coordinate system** and **units**. The units you state here become the map's units. If they are
wrong, the map cannot be made to fit. The points appear in the table, not yet placed in the map.

## 3. Show where they are
1. Click **Place landmark**.
2. Click the point in the map. Zoom in first; in 2D, the height slice helps. [Snap](#snap-to-corners-and-poles) finds building
   corners and the center of poles for you.
3. Choose the name from the list, or type a new one with its coordinates.
   While nothing else has said the map's unit (no other control, no coordinate system), **Units** says whether you type meters
   or US survey feet, and the map is then in that unit.

If the path passes the same object twice, place it on both visits under the same name. This also removes doubled walls, and works
without surveyed coordinates.

### Snap to corners and poles
**Place landmark** turns [Snap](viewer.md#snap) on. In the Top view, a marker appears when the mouse is near a building corner (square)
or the center of a pole, trunk or column (circle), and a click places the landmark there:

- **In 3D** (Side, Perspective and FPV), click a corner or a pole anywhere up its height: the landmark goes to its foot. On open
  ground or a plain wall it goes to the point you click.
- **Its height is that of the ground at the foot**, where such points are usually surveyed. If yours was surveyed higher up, or the
  ground there is hidden, untick **V** for it.
- **Where the map shows the object twice,** once for each visit, the landmark goes to the one you point at. Zoom in until you can tell
  them apart.
- **No marker?** Then the landmark goes to the very point you click, as on a painted target or a plain wall. From above that is the
  highest point there, such as the edge of a roof.
- **A target close to a wall or pole:** zoom in, or press **F3** to turn Snap off.

**To find a point again,** click it in the table, or go through the table with the arrow keys: the view zooms to it. If it is placed
more than once, click it again for the next place. A point that is not placed yet is shown where its coordinates say, as soon as the
map has survey coordinates or enough other points are placed. That makes the rest easier to place.

## 4. Adjust
How Adjust works, and how far apart control should be: [Method and mathematics](methodology.md).

Click **Adjust map**. The table shows each point's error. Change anything and click it again as often as you like. **Undo** goes back one step; **Reset** goes back to the map as opened.
The [path shift](viewer.md#path-shift) then opens and shows with colored lines how far each part of the path moved.

You need at least two control points, or one landmark placed on two visits. **Use five or more, spread along the whole path**: two or three can leave a long path no
better than before.

### Horizontal, vertical, or both
Each surveyed point has two boxes in the table, before its coordinates:

| H | V | Adjust uses |
|---|---|---|
| ✓ | ✓ | Its x, y and height |
| ✓ |   | Only x and y. Good for a point whose height is uncertain or in another height system |
|   | ✓ | Only the height. Good for a level mark, or a point that is hard to place exactly in the map |
|   |   | Nothing: it is a check point |

- Click **Adjust map** again after a change.
- V shows a dash if the point has no surveyed height.
- What you leave out does not count in the point's error, or in the totals of the report. Rest the mouse on the error to see both
  parts.
- At least two points need H, because heights do not say where the map is. If the map is placed already, by GPS or a reference
  trajectory, all points may have only V; then only the heights change.

## Draw the control and lead lines
**Export → Control and lead lines…** writes a DXF drawing for CAD, in the map's units. Before **Adjust map**, it shows what
Adjust is going to correct; afterward, both what it corrected and what is left. Differences need at least two placed control points.
Its layers:

| Layer | Shows |
|---|---|
| `CONTROL`, `CHECK` | The surveyed points and their names |
| `LEAD_LINES` | From each place on the path where a point was picked to where the map shows that point. These are the ties that Adjust uses |
| `DIFFERENCES` | From there on to the surveyed point, with dx, dy and dz: what is left to correct |
| `TRAJECTORY` | The path through the keyframes |
| `LOOP_CLOSURES` | Between places on the path that loop closure matched to each other |
| `LANDMARKS` | Placed points without surveyed coordinates |
| `TRAJECTORY_BEFORE`, `LEAD_LINES_BEFORE`, `DIFFERENCES_BEFORE` | The same before Adjust bent the path, with the map only shifted and turned into place: `DIFFERENCES_BEFORE` is what Adjust had to correct |

The differences are surveyed minus mapped. In the [error table](report.md#trajectory-errors-at-surveyed-points) they have the opposite sign.
Maps from older versions do not hold their loop closures: **Run** again to draw them. On the command line:
`lio-sam-offline export MAP --out lines.dxf --control-lines yes`.

## 5. Best fit map, the last step
When you have finished editing and correcting, click **Best fit map**. It shifts and turns the finished map
as a whole onto the surveyed points. It does not bend the path, so the shape you have made stays exactly as it is. The table then
shows what is left at each point, and so does the [report](report.md).

- **How it differs from Adjust map:** Adjust also shifts and turns the map first, but then bends the path to the points. Use Adjust to
  correct the path, and this at the end, for example after moving a part by hand or correcting the path to a reference.
- If you click **Adjust map** after it, the path is bent again. Press **Best fit map** again then, if you still want it.
- It turns the map only as seen from above. The map stays level, because gravity has leveled it.
- It uses the points with H or V ticked, as Adjust does. Check points are left out, so they stay a fair test.
- Two points with H, more than 1 m apart, say where the map is and which way it points. If the map is placed already, one point is
  enough to shift it, and points with only V change only the heights.
- **Use points far apart, near the ends of the path.** An error of 5 cm at one of two points close together can mean meters at the far
  end. The viewer says so if it is more than 25 cm.
- Large errors that are left do not go away by repeating it. Look for a mistyped or misplaced point, or use **Adjust map**.

**Undo** and **Reset** work as after Adjust. On the command line it is [`move-to-control`](command-line.md).

To put the finished map into other coordinates, such as a site's own grid, or to scale it, use
[Localize](localize.md) instead.

## Recommendations
The list under the table says what would help most. Double-click a line to look at the place.

| It says | Do this |
|---|---|
| No control for … m of path | Add a point there. Shown for more than 100 m between control points, or 50 m before the first or after the last |
| With only two control points, a mistyped coordinate cannot be noticed | Add a third |
| All … points are used in Adjust | Set one or more to **Check only** |
| Only two control points correct horizontally | Tick H for a third |
| V is not ticked for any control point | Heights will not be corrected. Tick V where the height can be trusted |
| No control point has a height | Heights will not be corrected. Add z to some points if you need them |
| Check CP3: the other points put it … m from its surveyed position | Look for a typing mistake, or a point placed on the wrong object |

The last appears after **Adjust map**, and is worked out by leaving each point out in turn.

## How accurate is it?
The error after adjusting is always small, because the map was fitted to those very points. For a fair answer, **leave a few
surveyed points out**: select each and click **Check only**, or untick both H and V. Adjust then ignores it, and its error in the table is a real test of
the map. The [survey report](report.md) lists these points separately.

After adjusting, the map is in the coordinates of your control points. See [Files and export](files.md#coordinates).
