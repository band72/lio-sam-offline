# 2D and 3D editing: design

**Purpose:** let an operator correct a map from above (2D) or freely (3D), by hand or with control points, and warn them where the result is doubtful. 2D exists so that horizontal drift can be fixed without changing heights by accident.

**What it does**
- **2D | 3D switch** in the toolbar. The selection, edits and Undo carry over.
- **2D:** straight down, y (north, in survey coordinates) up, no perspective. Dragging pans. Path edits change only x, y and heading; the program enforces this, not just the controls.
- **Height slice** (2D only): shows and picks only points within a range of heights above or below the path, so that roofs and trees can be hidden. Measured from the keyframe that saw each point, because a fixed height fails on slopes. Maps that do not record their scans use plain height.
- **3D:** free view, with a handle per axis to move and to turn.
- **Path edits:** click both ends of a stretch, then drag its handles or type values. The change fades out over a set distance (10 m by default) on both sides. A stretch can also be deleted, with its points.
- **Undo** covers path edits, landmark changes, Adjust and Reset.
- **Control points without a height** (`name,x,y`) correct only the horizontal position. If none has a height, heights are left as they are.
- **Advice** after Adjust and while placing: long stretches without control, too few points to notice a mistake, no heights, and a point that disagrees with the others.

**Rules**
- Adjust starts from the map as edited by hand. Reset returns to the map as opened.
- A turn is about the middle of the stretch, around the map's axes.
- Undo keeps at most 10 steps and about 2 GB of maps.
- After Adjust every point fits, even a mistyped one. So the disagreement check leaves out each point in turn and measures where the others put it, compared with how uncertain that is. It needs four points and names only the worst, because one bad point spoils its neighbours too.
- All logic that changes a map is in `liblio_sam`.

**Approaches considered**
- **One window with a mode (chosen):** one selection, one Undo, and the same tools in both.
- **Two views side by side:** shows height while editing in plan, but halves the space and doubles drawing for maps of millions of points.
- **A separate 2D window on a flattened picture:** faster to draw, but a second editor to keep in step.

**Not included:** redo, `adjust` on the command line, control points along lines, coordinate system conversion.
