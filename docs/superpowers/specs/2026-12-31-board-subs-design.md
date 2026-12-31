# board-subs: checking submittals for a Board

Renamed to `certifying-map` on 2026-12-31: command, menu, settings file and folder. This design keeps its first name.

## Why
A reviewer should be able to point the program at a folder of submittals and get, without doing each by hand, what is there, what
accuracy each map meets, where it falls short and what to do about it. Criteria: ASPRS Positional Accuracy Standards, Edition 2,
Version 2 (2024), and NSSDA. Chosen by the user on 2026-12-31.

## Input
A folder that is one submittal, or holds one per subfolder. A submittal holds a map folder (itself, or a subfolder). Of several
maps the adjusted one is used (it has unadjusted.pcd), else one with landmarks, else the last by name, and the report says which.
Optional `board-subs.yaml`: project, surveyor, target_horizontal_cm, target_vertical_cm, survey_horizontal_cm,
survey_vertical_cm. Nothing in the input is changed.

## Checks
- **Completeness**, each item present or missing: control and check points (CSV), 3D edges and lines (PLY with `element edge`),
  imagery (images in `imagery/` or `images/`), adjusted trajectory (CSV), trajectory before adjustment (`*before*.csv`), point cloud
  (LAS), survey report, audit trail, datum and metadata statement (`datum*` or `metadata*`), certification (`certification*`).
- **Accuracy**, worked out again from the map: only independent check points. ASPRS class for horizontal and vertical, NSSDA 95%.
  With a target: pass or fail. Without independent check points: not verified. Fewer than 30: said so.
- **Submitted coordinates**: the CSV must agree with what the map was given (1 mm).
- **Points not marked in the map**: looked for as a corner or pole within 0.5 m of the surveyed position, and labelled as found
  automatically. A check point that nothing was fitted to counts; one not found is a deficiency.

## Deficiencies
Each says what, which points or places, and a recommendation.

## Output
For each submittal: board-report.html, edges-and-lines.ply, edge-points.ply, survey-report.html, trajectory-adjusted.csv,
trajectory-before.csv (if the map keeps the earlier path), cloud.las (if the map is in survey coordinates). For the folder:
summary.html and summary.csv. Files the program makes are never counted as submitted.

## 3D edges and lines
From the points standing 0.5 to 2.5 m above the ground: straight walls give an outline at the ground and at the top, walls that
meet give a vertical corner edge, poles one vertical line. Only what the points support; nothing is guessed. PLY with vertices in
full coordinates (double) and `element edge`. edge-points.ply holds LIO-SAM's edge points.

## Run it
`lio-sam-offline board-subs FOLDER --out OUT`, and Tools → Board submittals… in the viewer.

## Not in it
Reading a submitted LAS, DXF or image; judging imagery or signatures; other standards.

## Approaches
A plugin in this program (chosen: reuses the accuracy, advice and corner code) or a separate script reading exported files
(would repeat that code and could not look for unmarked points).
