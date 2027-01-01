# Measuring in 3D with snap

## Why
Measuring and snapping work only in the view from above, where heights do not count. Someone looking at the map in 3D cannot ask how
high a wall is, how long a slope is, or how far it is from the foot of a pole to its top.

## What it does
- **Tools → Measure in 3D** (Ctrl+Shift+M), next to **Measure in 2D**. It uses the same panel, titled by the tool that is on.
- From the view from above it goes to Perspective. After that any view can be chosen, and the tool stays on.
- **Distance** and **Path**. No Area.
- A distance shows the straight (slope) distance, the horizontal distance and the height difference, second place minus first. A path
  shows the straight and horizontal lengths of all legs, and the height of its end over its start. Survey coordinates add the azimuth.
- Both tools keep their measurements in one list. Each tool draws only its own on the map. **Copy** copies all.

### What a click takes, the first that applies
1. A place of the unfinished measurement, within 5 pixels on screen.
2. With snap on: a placed landmark within 10 pixels on screen.
3. With snap on: **Corner** or **Center**, if the foot of that object is within 10 pixels on screen. Higher up on the object, this
   does not apply.
4. The scanned point under the mouse (**Point**): the one nearest the eye within 6 pixels.
5. Nothing there: nothing is taken, and the status bar says so.

A marker shows what would be taken. F3 turns snapping off; then only 1 and 4 apply, without a marker.

## Not in it
- No change to Measure in 2D: what it shows, takes and copies stays the same while no 3D measurement exists.
- No new kinds of targets such as roof corners, edges or pole tops as objects.
- No 3D snap for placing landmarks or for the trajectory editor.
- Measurements are still not saved with the map.

## Limits
- **Corner** and **Center** need a map that records which scan each point came from. Imported point clouds offer **Point** only.
- Points hidden by the height slice or by turning the map off are not taken.

## Approaches
| Way | Trade-off |
|---|---|
| **3D measuring with snap** (chosen) | Gives the most new use for moderate work |
| 3D snap when placing landmarks | Smallest, but adds little beyond the view from above |
| New kinds of 3D targets | Most work, and least reliable where scans are thin |

Chosen by the user on 2026-12-31. A separate menu entry rather than one tool that behaves by view: it matches the existing name
"Measure in 2D", and a measurement never changes its meaning when the view changes. That, leaving out Area, and Point as fallback
are my calls.
