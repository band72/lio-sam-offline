# Editing the path

[Guide](README.md) · Before: [The viewer](viewer.md) · Next: [Trajectory](trajectory.md)

You can move, turn or delete a part of the path. Its map points go with it.

> **If you have control points, use [Adjust map](control-points.md) first.** It corrects the whole path from measurements. Moving
> by hand is for what remains, such as one part that slipped, or a stretch to remove. When all is done, you can
> [move the whole map to control](control-points.md#5-last-step-move-the-whole-map-to-control) without bending it again.

## Select a part
1. In **Edit path**, click **Select stretch**. The view changes to 2D the first time.
2. Click the path at one end, then at the other. The part is highlighted and handles appear in the middle.

Or drag over the stretch in the graph of the [Trajectory panel](trajectory.md).

**Clear** selects nothing. **Esc** cancels.

## Move or turn it
**With the mouse,** drag a handle:

| Handle | Does |
|---|---|
| Arrow | Moves along one axis |
| Square | Moves freely, level |
| Ring | Turns |
| Upright arrow, in Side or Perspective | Raises or lowers |

**Side** is the easiest view for heights: its handles only raise, lower, shift along the picture and tilt.

The path follows while you drag; the map points follow when you let go.

**With numbers,** type the amounts and click **Move**: X, Y, Z in metres, and Tilt X, Tilt Y and Heading in degrees. In 2D
only X, Y and Heading count.

**Blend** is how much of the path on each side shares the change, so that there is no jump. The default is 10 m. Use more for
larger moves; 0 moves only the selected part.

**For heights along the path,** [drag the grips in the height graph](trajectory.md#correct-the-heights).

To type the coordinates of one position instead, use the [Trajectory panel](trajectory.md#the-trajectory-panel).

## Edit single nodes
**View → Trajectory editor** (Ctrl+E) hides the map and shows the path from above, with a node for each of its positions:

| In the picture | Is |
|---|---|
| Light blue dots on the orange line | The nodes and the path |
| Pink dot | A control point as seen in the map |
| Green or violet dot | Its surveyed place: green for control, violet for check only |
| Larger green node | A node tied to a control point by a yellow line: **Adjust map** pulls the path to it |
| Larger violet node | A node tied to a check point, or to a surveyed point with H and V both unticked: Adjust ignores it, so it tests the map. A node tied to both kinds is green |
| Yellow line | From the scanner to the control point as it saw it |
| Red line | The difference: from the point in the map to its surveyed place |
| Grid | Coordinates, in the units you chose. **Grid lines** turns it off |

Before **Adjust map**, the surveyed places are fitted onto the map as a whole, which takes at least two placed control
points. Where a map is good, the pink dots and red lines are hidden under the green ones; zoom in to see them.

- **Drag a node** to move it. Drag beside the path to move the view; the wheel zooms. Zoom in where the nodes touch.
- **Click a node** to choose it, or type its number. The panel names the points it is tied to. Then type its X, Y or Z and click **Move node**.
- With [Snap](viewer.md#snap) on (F3), the node under the mouse is marked with its number, and a node dragged onto another one,
  such as from an earlier pass, takes exactly its X and Y.
- **Blend** is how much of the path on each side follows. With 0 only that node moves, which leaves a kink.
- **Insert node** adds a node where a scan was taken. The small ticks between the nodes are those scans: zoom in, click one,
  then click **Insert node**. Nothing moves when you insert it. It has no map points of its own, so dragging it moves the
  points of its neighbours as far as **Blend** reaches; with Blend 0 no point moves until you
  [rebuild from the recording](#rebuild-from-the-recording). A map that did not record its scans has no ticks: process
  the recording again.
- **Delete node** removes that position and the map points it recorded. On a node that you inserted, and that has no
  points, it only takes the node away again.

The map points move along, and **Undo** goes back. **Close editor**, Ctrl+E or another view returns to the map.

## Smooth it
**Smooth** takes the shaking out of the selected stretch, over the distance beside the button. Bends longer than that stay. Use it
where the path trembles although the scanner moved evenly. It hides errors rather than correcting them, so do not use it on
a path that really was bumpy. In Side, Perspective and FPV only: it changes heights and tilt too.

## Delete it
**Delete stretch** removes that part of the path and its points. Use it for a bad start or end, or for standing still among
moving people.

## Rebuild from the recording
A run keeps a thinned part of each scan. **Tools → Rebuild from recording…** reads the recording again and puts its points
where the path is now, with all your corrections. Nothing is matched again: the path, landmarks and adjustment stay exactly as
they are, and the points become denser.

1. Open the corrected map, and import the recording it was made from, with the same settings (**File → Import bag…**).
2. Choose **Tools → Rebuild from recording…** and how much to thin.
3. Name a new folder. The result is saved there and opened. The map you had stays as it was saved. **Stop** ends it early and keeps nothing.

| Thinning | Keeps |
|---|---|
| **None** | Every measured point. Can take many gigabytes of memory, and slows the viewer and other programs |
| **One point every …** | In each cube with sides this long, the point that was measured from closest by. 0.05 m is usual; the finest is 0.005 m |

**Scans:** every scan with a place on the path, or the keyframes only, which is quicker and gives fewer points. Scans that the run
skipped have no place, and are left out.

For example, a real 7-minute recording with a 16-line scanner gave 5.0 million points when mapped. Rebuilt, it had 11.5 million at 0.10 m, 27.1
million at 0.05 m, and 75.9 million without thinning.

- More points do not make the map more accurate: that is up to the path. What moved during the recording, such as cars and
  people, shows more clearly too.
- Points beyond the least and largest distance in [Settings](settings.md#lidar) are left out.
- The result can be edited, adjusted and rebuilt again like any map. The [report](report.md) says how it was rebuilt; for a map rebuilt
  before the program recorded that, rebuild it once more.
- The errors at control and check points do not change: each point stays where you placed it. To test the new points,
  [remove the check points and place them again](methodology.md#rebuilding-the-points-from-the-recording) in the rebuilt map.
  The report names those that were marked before.
- After a rebuild, editing the path or Adjust moves the points with their keyframes, in blocks. Rebuild again afterwards; the
  report says so until you do.
- Rebuild last, after correcting: editing a map with many points is slower.

On the [command line](command-line.md): `lio-sam-offline rebuild MAP BAG --config PARAMS.yaml --out FOLDER --spacing 0.05`.

## Good practice
- In 2D, turn on the height slice so that walls show as thin lines, and move until they line up.
- Work in small steps. **Undo** goes back one step.
- Answer the question below the map: why. It goes into the [audit trail](audit.md), which the program keeps by itself.
- Surveyed check points that were already placed where you edit are no longer called independent in the report.
- Then **Save map** (Ctrl+S). To leave the map you opened as it is, use **File → Save map as…** and name a new folder.

Maps made by early versions cannot be edited: process the bag again.
