# Partial certification: an approved area

## Intent
A site usually has an area of interest. A board can certify only that part, shown by a dotted outline.

## Approaches
- **An outline clicked in the viewer's top view, saved as `approved-area.csv`, which a submitter can also write.** Chosen by the user.
- Typed or imported coordinates only: less work, but nobody can see what they are certifying while choosing it.

## Design
- A plugin, `plugins/approved-area/`. certifying-map uses the file when the submittal holds it beside `certifying-map.yaml`;
  without it the whole site is judged, as before.
- The file: a heading `x,y`, then one corner per line, in the units of the control files. At least 3 corners, sides not crossing.
  A file that cannot be used stops a pass; it is never ignored silently.
- Only check points inside count. Those outside are listed with their errors. A pass needs at least 20 inside, not all within a
  third of the outline's width and length. Missing listed corners or disagreeing files outside do not stop it.
- The report says "certified only within the outline", gives the outline's size and share of the site, and draws a plan with the
  outline dotted. The summaries say so too.
- After the review: the scan must reach two thirds of the outline, an outline cut around bad points stops a pass, and what
  is left out is said at the top.
- Viewer: Tools → Approved area. Click corners, save the file, open one to see it.
- Not in it: more than one area, holes, or cutting the delivered files to the area.
