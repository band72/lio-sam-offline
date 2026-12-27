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

To type the coordinates of one position instead, use the [Trajectory panel](trajectory.md#the-trajectory-panel).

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
- Then use **Save map folder…** with a new folder. The map you opened is never changed.

Maps made by early versions cannot be edited: process the bag again.
