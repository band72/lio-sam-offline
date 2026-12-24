# The viewer

[Guide](README.md) · Before: [Settings](settings.md) · Next: [Editing the path](editing.md)

## The window

| Where | What |
|---|---|
| Top | Import bag, Settings, Run, [Georeference](georeference.md), Open map, Save map folder, Export, Undo, 2D and 3D |
| Left: **Display** | What is shown and how; facts about the map and the bag |
| Middle | The map |
| Right: **Landmarks** | [Control points](control-points.md), Adjust map, and recommendations |
| Right: **Edit path** | [Moving and deleting](editing.md) parts of the path |
| Bottom | Messages, the recording time, and progress |

## Top, Side and Perspective
The three buttons at the top middle of the map choose where you look from:

| Button | View |
|---|---|
| **Top** | Straight down. The same as **2D** |
| **Side** | Level, to see heights, floors and drift in z. Click it again for the next side |
| **Perspective** | Free view that you can turn. The same as **3D** |

Top and Side have no perspective, so sizes are the same everywhere in the picture. What is in the middle stays in the middle when
you change the view.

## 2D and 3D
- **2D** looks straight down. Editing changes only x, y and heading, never height or tilt.
- **3D** can be turned freely. Editing can change everything.

The first time you place a landmark or select part of the path, the view changes to 2D, where that is easier. Once you have
chosen a view yourself, it stays as you set it.

In 2D, **Height slice** hides what is in the way. Tick **Show only heights** and give a range measured from the path nearby:
−3 to 1 m hides roofs and treetops.

## Mouse

| | Perspective | Top and Side |
|---|---|---|
| Left drag | Turn | Move |
| Middle drag, or Shift + left drag | Move | Move |
| Wheel | Zoom | Zoom |
| Click the path | Shows the recording time there | The same |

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
