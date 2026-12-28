# The viewer

[Guide](README.md) · Before: [Settings](settings.md) · Next: [Editing the path](editing.md)

## The window

| Where | What |
|---|---|
| Menus at the top | Everything in order: see [below](#the-menus) |
| Left: **Display** | What is shown and how; facts about the map and the bag |
| Middle | The map |
| Right: **Landmarks** | [Control points](control-points.md), Adjust map, and recommendations |
| Right: **Edit path** | [Moving and deleting](editing.md) parts of the path. In the [trajectory editor](#trajectory-editor), its nodes |
| Below the map: **Trajectory** | [Graphs, coordinates and checks](trajectory.md) of the path. **View → Panels** hides and shows it |
| Bottom | Messages, the recording time, and progress |

## The menus

| Menu | For |
|---|---|
| **File** | Import a recording, surveyed points or a reference trajectory; open, [save](files.md#saving) and close maps; exit |
| **Edit** | Undo, Reset, landmarks, and parts of the path: select, smooth, delete |
| **View** | Top, Side, Perspective, FPV, the [trajectory editor](#trajectory-editor); layers, panels, full screen (F11) |
| **Export** | The map, trajectory, landmarks, control and lead lines, errors, and the [survey report](report.md) |
| **Tools** | Run, Settings, Undo, Adjust map and the last step, [Georeference](georeference.md), and correcting the path to a reference |
| **Help** | This guide, also without the internet: the [step-by-step guide](step-by-step.md) (F1), every page by subject, mouse and keys, and the version |

A grey line needs something that is not there yet, such as a map or a selection. The help window has a search field above its contents;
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
position of the path is a node that you can move. See [Editing single nodes](editing.md#edit-single-nodes).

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

## Undo
**Undo** goes back up to 10 steps, fewer with very large maps, so that memory does not run out. **Reset** in the Landmarks panel
goes back to the map as opened and keeps the landmarks.

## Keys
| Key | Does |
|---|---|
| Ctrl+I, Ctrl+O, Ctrl+S | Import a bag, open a map folder, save the map |
| F5 | Run, or stop |
| Ctrl+Z | Undo |
| Ctrl+1 to Ctrl+4 | Top, side, perspective, first person |
| Ctrl+E | Trajectory editor, and back |
| Ctrl+0 | Show everything |
| F11 | Full screen |
| F1 | The step-by-step guide |
| Ctrl+S | Save map |
| Ctrl+Shift+S | Save map as… |
| Ctrl+W | Close map |
| Ctrl+Q | Exit |

## Small screens
The side panels scroll. To make room for the map, close a panel with the × in its corner; **View → Panels** brings it back. Drag the
border between two panels to change their size.
