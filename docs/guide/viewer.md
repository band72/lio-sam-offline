# The viewer

[Guide](README.md) · Before: [Settings](settings.md) · Next: [Editing the path](editing.md)

## The window

| Where | What |
|---|---|
| Menus at the top | Everything in order: see [below](#the-menus) |
| Left: **Display** | What is shown and how; facts about the map and the bag. **Color by** height, intensity, class, the file's colors, or [Theme-1, Theme-2 and Theme-3](../../plugins/color-themes/README.md): rainbow elevation, grayscale intensity, and elevation shaded by intensity |
| Middle | The map |
| Right: **Properties**, tab **Landmarks** | [Control points](control-points.md), Adjust map, and recommendations |
| Right: **Properties**, tab **Topics** | What the imported recording holds and where it disagrees with the settings, or the header of an opened LAS, LAZ, PLY or PCD file: [ROS topics](../../plugins/ros-topics/README.md) |
| Right: **Properties**, tab **Config** | Every setting of the map's run by sensor, or of the next run: [report config](../../plugins/report-config/README.md) |
| Right: **Properties**, tab **Logs** | The [error log](#error-log), newest first, with **Export log…**, and the [SLAM warnings](#slam-warnings) of the map |
| Right: **Edit path** | [Moving and deleting](editing.md) parts of the path. In the [trajectory editor](#trajectory-editor), its nodes |
| Below the map: **Trajectory** | [Graphs, coordinates and checks](trajectory.md) of the path, and [grips to correct its heights](trajectory.md#correct-the-heights). **View → Panels** hides and shows it |
| Bottom | Messages, the recording time, and progress |

## The menus

| Menu | For |
|---|---|
| **File** | [Record from an Ouster](recordings.md#recording-an-ouster); import a recording, surveyed points or a reference trajectory; open, [save](files.md#saving) and close maps; exit |
| **Edit** | Undo, Reset, landmarks, and parts of the path: select, smooth, delete |
| **View** | Top, Side, Perspective, FPV, the [trajectory editor](#trajectory-editor), the [path shift](#path-shift); layers, panels, full screen (F11) |
| **Export** | The map, trajectory, landmarks, control and lead lines, errors, and the [survey report](report.md) |
| **Tools** | Run, [Rebuild from recording](editing.md#rebuild-from-the-recording), Undo, [measuring](#measuring), [snap](#snap), [SLAM warnings](#slam-warnings), [Clean map](#clean-map), [Survey steps](#survey-steps), Adjust map, Best fit map, [Georeference](georeference.md), and correcting the path to a reference |
| **Settings** | One line for each group of [settings](settings.md): Mapping, Units, Loop closure, Lidar, IMU, GPS and Limits. Always open, also before a recording is imported and during a run: changes are kept for the next run |
| **Help** | This guide, also without the internet: the [step-by-step guide](step-by-step.md) (F1), every page by subject, mouse and keys, and the version |

A gray line needs something that is not there yet, such as a map or a selection. The help window has a search field above its contents;
it leaves only the parts with all the words you type.

The shortcuts are listed under [Keys](#keys).

## Top, Side, Perspective and FPV
The four buttons at the top middle of the map choose where you look from:

| Button | View |
|---|---|
| **Top** | Straight down. The same as **2D** |
| **Side** | Level, to see heights, floors and drift in z. Click it again for the next side |
| **Perspective** | Free view that you can turn. The same as **3D** |
| **FPV** | First person: from the path, looking the way the scanner went. See [below](#fpv-first-person-view) |

Top and Side have no perspective, so sizes are the same everywhere in the picture. What is in the middle stays in the middle when
you change the view.

### FPV: first person view
You are where the scanner was. Use it to look into rooms, along walls and under trees, or to show a client around.

| To | Do |
|---|---|
| Look around | Drag with the left button, or Left and Right (A and D) |
| Move along the path | Wheel, Up and Down (W and S), or the slider at the bottom |
| Travel by itself | **Play**, or Space. 5 m/s; it stops at the end |

The bottom of the window shows the recording time at that place. While a map is being built, the view travels with the scanner
until you move it yourself. Handles for editing are not shown in this view. It needs a path, so not for single `.pcd` or `.ply` files.

## 2D and 3D
- **2D** (Top) looks straight down. Editing changes only x, y and heading, never height or tilt.
- **3D** (Perspective) can be turned freely. Editing can change everything.

The first time you place a landmark or select part of the path, the view changes to 2D, where that is easier. Once you have
chosen a view yourself, it stays as you set it.

In 2D, **Height slice** hides what is in the way. Tick **Show only heights** and give a range measured from the path nearby:
−3 to 1 m hides roofs and treetops.

## Trajectory editor
**View → Trajectory editor** (Ctrl+E) shows only the path, the control points and their lines, from above and over a grid. Every
position of the path is a node that you can move. See [Editing single nodes](editing.md#edit-single-nodes). Small ticks are the scans between the nodes, where you can [insert a node](editing.md#edit-single-nodes).

## Path shift
**View → Path shift** (Ctrl+D) shows how a correction moved the path. It opens by itself after **Adjust map**, **Best fit map**,
**Georeference** and correcting the path to a reference, and plays the movement once. Untick **Open this after each correction** if you
do not want that.

![A colored line at each keyframe, longest and red at the two corners that moved most](../images/path-shift.png)

- **At every keyframe stands a colored line:** blue moved least, then cyan, green and yellow, and red moved most. The scale beside the map
  gives the figures. The gray path is where it was, the white one where it is now. The map turns gray meanwhile.
- **The lines are drawn larger than true,** because a few centimeters cannot be seen on a whole site. The map says how many times. The scale,
  the graph and all figures are true.

| Control | For |
|---|---|
| **Compare with** | **Before Adjust**: only how the path was bent. **Before the last change**: also moving the whole map, georeferencing and path edits. **The map as opened** |
| **Color by** | All movement, only horizontal, or only height: then red went up, blue went down and gray stayed |
| **Lines** | **Beside the path**: as long as it moved, to be seen from every side; heights point left for up and right for down. **The way it moved**: the direction itself. From above that shows no change of height |
| **Enlarge** | Automatic, or 1 to 1000 times |
| **Play**, slider | The path moving from before to now |
| **Go to largest** | Zooms to the keyframe that moved most. Pointing at the graph marks a keyframe, and a click goes there |
| **Save picture…** | The map as you see it, with the scale. The [survey report](report.md) has pictures of the movement by itself |

**How to read it:** a good correction grows and fades smoothly along the path. A sudden jump, or one short red stretch at a single control
point, can mean that this point is wrong or badly placed: compare it with its neighbors and the
[check points](control-points.md#how-accurate-is-it). The movement is not the error of the map, but what Adjust did about it.

After placing a map that had no survey coordinates, both starts are laid on each other, since the position it had before means nothing. You
then see how it turned and bent. Maps that were adjusted and saved earlier can be shown too.

## Measuring
**Tools → Measure in 2D** (Ctrl+M) shows the map from above and measures between the places you click. Distances are horizontal:
heights do not count. For heights and slopes, use [Measure in 3D](#measuring-in-3d).

| Measure | For | How |
|---|---|---|
| **Distance** | Between two buildings, the width of a road, from a pole to a wall; comparing with a tape or a plan | Click two places |
| **Path** | A route, a fence or a cable with bends | Click along it. Click the last place again, or press Enter, to end |
| **Area** | A roof, a yard or a parking area, and the length around it | Click the corners. Click the first one again, or press Enter, to close |

- **Meters or feet:** those of the [map](georeference.md#units). Feet are US survey feet;
  over 100 m international feet differ by 0.2 mm. Large areas are also given in hectares or acres.
- **Snap** is on at first, see [below](#snap). Turn it off to measure from exactly where you click.
- **Zoom in before you click** when things stand close together. Drag still moves the view.
- **Trees and roofs in the way?** Use the [height slice](#2d-and-3d): hidden points are not snapped to.
- **Backspace** removes the last place, and **Esc** the unfinished measurement; Esc again closes the tool.
- **Copy** puts the list with all coordinates on the clipboard, for a spreadsheet. Measurements are not saved with the map, and are
  removed when the map changes, for example by Adjust.

In survey coordinates you also see the azimuth from grid north, and how far east and north. Distances are then grid distances: in UTM they
differ from those on the ground by up to 4 cm per 100 m, and more at greater heights.

### Measuring in 3D
**Tools → Measure in 3D** (Ctrl+Shift+M) measures between places in any view: Perspective, Side, FPV or Top. From the view from above
it goes to Perspective first. Click to take a place, and drag to turn or move the view, as always.

- **Distance** and **Path** only. There is no Area: places at different heights do not lie flat.
- A distance shows the straight length, along the slope; **Horizontal**, as seen from above; and **Height**, the second place minus
  the first. A path adds up its legs, and its height is the end over the start.
- The list and **Copy** are shared with Measure in 2D, where these are marked **3D**. Each tool draws only its own on the map.
- A click takes a scanned point. Where there is none, nothing is taken.

With Snap on, a marker shows what a click would take:

| Marker | Takes |
|---|---|
| Plus, **Point** | The scanned point under the mouse: a roof edge, a wire, the top of a pole |
| Square **Corner** or circle **Center** | The place at the foot of a building corner or of something round. Point at the foot: higher up you get the point |
| Diamond, **Landmark** | A landmark you placed, or a place of the unfinished measurement |

**Corner** and **Center** are there for maps made from a recording, which know which scan saw each point, and for
[LAS and LAZ files](#las-and-laz-files). A `.pcd` or `.ply` file offers **Point**. In a map of several million points the marker follows
the mouse with a slight delay.

### Snap
**Tools → Snap to corners and centers** (F3), or the same switch in the measuring panel. It works in the Top view while you measure, in
every view with [Measure in 3D](#measuring-in-3d), and in every view while you place landmarks: in 3D a click anywhere up a corner
or pole goes to its foot. A marker shows
what a click within 10 pixels would take.

| Marker | Takes |
|---|---|
| Square, **Corner** | The corner of a building: where the lines through its two walls cross |
| Circle, **Center** | The center of something round, up to 6 m across: a light pole, a trunk, a column, a tank. About half of it must be scanned |
| Diamond, **Landmark** | A landmark you placed |
| Cross, **Wall** | The nearest place on a wall, if none of the others is near |

In the [trajectory editor](editing.md#edit-single-nodes) it snaps to the nodes of the path instead:

- A square marked **Node 152** shows which node a click or drag within 9 pixels would take.
- A dragged node that comes within 10 pixels of another lands exactly on it in X and Y, such as on a node from another pass
  along the same street. Its height stays. Nodes within 2 m of it along the path, or within **Blend** if that is more, do not
  count, so that it can be moved a little without sticking to its neighbors.

No marker: the click counts exactly where it is, as on open ground. [Landmarks](control-points.md#snap-to-corners-and-poles) snap only to
corners and centers, and **Place landmark** always starts with Snap on.

- It looks only at what stands 0.5 to 2.5 m above the ground there, so roofs, treetops and the road do not disturb it. Walls hidden
  behind parked cars or hedges can be missed.
- In an adjusted synthetic map with 14 surveyed corners and poles, 8 of 9 distances were within 1.5 cm of the surveyed ones, and one
  within 4 cm, also with the whole site in view. The corners lay within 1 cm of the map's own walls: the rest is the map's error.
  Real scans are noisier.

## Edges and lines
**Tools → Edges and lines…** draws the lines of a PLY file over the open map or cloud, such as the `edges-and-lines.ply` that
[Certifying map](certifying-map.md) writes, or lines drawn in other software. Opening such a file with **File → Open map file**
does the same while a map is open.

- Wall feet are blue, wall tops violet, corners red and poles green; lines of an unknown kind are white.
- The thin gray lines are a 0.5 m grid on scanned walls, laid only where there are points. They are not edges of anything:
  each crossing is a place to measure to.
- Opened with no map, such a file is shown by itself.
- With [Snap](#snap) on, both Measure tools take the end of a line near the mouse.
- The file must be in the same coordinate system as the map. One that does not say its unit is read in the map's unit.
- Choose the menu item again to take the lines off. They also go when the map is changed or closed.
- The trajectory editor does not show them. Lines are not saved with the map.

## Mouse

| | Perspective | Top and Side |
|---|---|---|
| Left drag | Turn | Move |
| Middle drag, or Shift + left drag | Move | Move |
| Wheel | Zoom | Zoom |
| Click the path | Shows the recording time there | The same |
| Click a point in the Landmarks table | Zooms to it | The same |

**Esc** cancels placing or selecting. **Ctrl+Z** undoes.

## Recording time
The time is at the bottom, in seconds and in nanoseconds:

```text
Time 1573567236.701553001 s  =  1573567236701553001 ns
```

While mapping it is the time of the current scan; otherwise, of the path position you last clicked. You can select and copy it.
"≈" means the map was made by an older version, which stored only a rounded time.

## Opening maps
**Open map** takes a map folder made by this program, or a single `.pcd` or `.ply` file. Single files can be viewed and
exported, but not edited: they do not say which scan each point came from.

### LAS and LAZ files
**File → Open map → LAS or LAZ file…** opens a finished cloud, such as an aerial survey or a delivery from someone else, to look at and
measure. A `.las` or `.laz` file chosen elsewhere is recognized by its name. LAS 1.0 to 1.4; LAZ with point formats 0 to 3 and 6 to 8.

- **View only.** Adjust, landmarks, editing, saving and export are switched off. The file is never changed.
- **Views and measuring:** Top, Side and Perspective, and [Measure](#measuring) in 2D and 3D with Snap. A foot of a corner or pole is
  found only where the file has points up its sides, which aerial surveys mostly do not.
- **Color by** height or intensity, and by **class** or the points' own **color** where the file has them. Classes: ground brown,
  vegetation green, building red, water blue, bridge deck yellow, every other class gray. Or by one of the
  [three themes](../../plugins/color-themes/README.md), as for maps.
- **Height slice** takes the file's own elevations.
- **Units** are those the file states, meters or US survey feet, for distances, coordinates and heights. A file in another unit, or
  that states none, is shown in meters, and the window says so. A file in longitude and latitude cannot be opened.
  Where heights are in another unit than positions, they are shown in the positions' unit, and the window says so.
- **Large files:** at most 20 million points are drawn, taken evenly: every second, third or fourth one and so on. The window says
  which, such as "1 in 4 of 72,082,368". Points marked as noise or withheld are left out and counted.
- A file of 72 million points (430 MB LAZ) took about half a minute to open.

## Error log
**Help → Error log…** lists every error the viewer and the command line met, newest first, with what was being done and
which map or recording. The **Logs** tab on the right shows the same as it happens. **Export log…** saves it as CSV or a web page. See [the error log](troubleshooting.md#the-error-log).

## SLAM warnings
**Tools → SLAM warnings** lists where the run that made the map had trouble. Those stretches of the path are orange.
Double-click a warning to go there; **Export log…** saves the list as CSV or a web page.

| Warning | What happened |
|---|---|
| IMU restarted | The IMU estimate became implausible and was started again |
| Too few features | A scan had too few edges or flat surfaces to be matched; its position is the IMU's guess |
| Weak geometry | The surroundings did not fix every direction, as on open ground or along a long wall |
| Scan skipped | A scan had no points, or no IMU data around it |
| GPS not used, GPS disagrees | With [GPS while mapping](settings.md#gps-while-mapping) turned on |

Maps made by version 0.3.0 or earlier have no log: process the recording again.

## Clean map
**Tools → Clean map** removes what is not part of the place. It asks for the box around the vehicle or whoever carried the
scanner, as the lidar sees it: x from, x to, y from, y to, z from, z to, in meters. It also removes things that moved, such as
passing cars and people, where scans made at other times see past them. A car that stood still during the recording stays.
**Undo** takes it back.

## Survey steps
**Tools → Survey steps** lists what stands between a recording and a certified map, marks what the open map has behind it, and
has a button for the next step. Double-click any step to do it.

## Undo
**Undo** goes back up to 10 steps, fewer with very large maps, so that memory does not run out. **Reset** in the Landmarks panel
goes back to the map as opened and keeps the landmarks.

## Keys
| Key | Does |
|---|---|
| Ctrl+I, Ctrl+O, Ctrl+S | Import a bag, open a map folder, save the map |
| Ctrl+Shift+R | Record from an Ouster |
| F5 | Run, or stop |
| Ctrl+Z | Undo |
| Ctrl+1 to Ctrl+4 | Top, side, perspective, first person |
| Ctrl+E | Trajectory editor, and back |
| Ctrl+D | Path shift, and back |
| Ctrl+M | Measure in 2D, and back |
| F3 | Snap to corners and centers, on or off |
| Ctrl+0 | Show everything |
| F11 | Full screen |
| F1 | The step-by-step guide |
| Ctrl+Shift+S | Save map as… |
| Ctrl+W | Close map |
| Ctrl+Q | Exit |

## Small screens
The side panels scroll. To make room for the map, close a panel with the × in its corner; **View → Panels** brings it back. Drag the
border between two panels to change their size.
