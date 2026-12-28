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
| Green or cyan dot | Its surveyed place: green for control, cyan for check only |
| Yellow line | From the scanner to the control point as it saw it |
| Red line | The difference: from the point in the map to its surveyed place |
| Grid | Coordinates, in the units you chose. **Grid lines** turns it off |

Before **Adjust map**, the surveyed places are fitted onto the map as a whole, which takes at least two placed control
points. Where a map is good, the pink dots and red lines are hidden under the green ones; zoom in to see them.

- **Drag a node** to move it. Drag beside the path to move the view; the wheel zooms. Zoom in where the nodes touch.
- **Click a node** to choose it, or type its number. Then type its X, Y or Z and click **Move node**.
- **Blend** is how much of the path on each side follows. With 0 only that node moves, which leaves a kink.
- **Delete node** removes that position and the map points it recorded.

The map points move along, and **Undo** goes back. **Close editor**, Ctrl+E or another view returns to the map.

## Smooth it
**Smooth** takes the shaking out of the selected stretch, over the distance beside the button. Bends longer than that stay. Use it
where the path trembles although the scanner moved evenly. It hides errors rather than correcting them, so do not use it on
a path that really was bumpy. In Side, Perspective and FPV only: it changes heights and tilt too.

## Delete it
**Delete stretch** removes that part of the path and its points. Use it for a bad start or end, or for standing still among
moving people.

## Good practice
- In 2D, turn on the height slice so that walls show as thin lines, and move until they line up.
- Work in small steps. **Undo** goes back one step.
- Then **Save map** (Ctrl+S). To leave the map you opened as it is, use **File → Save map as…** and name a new folder.

Maps made by early versions cannot be edited: process the bag again.
