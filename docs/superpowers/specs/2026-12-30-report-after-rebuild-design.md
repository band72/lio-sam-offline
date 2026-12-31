# Survey report after rebuilding: design

Date: 2026-12-30. Approved in conversation.

## Intent
The survey report must not let a reader think more was tested, or is more exact, than is so. Two cases follow
"Rebuild from recording", where it says nothing today.

1. **Path changed afterwards.** The points move with their keyframe, in blocks. A new rebuild would place the points of
   each scan along the new path, so the delivered points are less exactly placed than they could be.
2. **Check points marked before rebuilding.** Their sightings are tied to keyframes, so their errors stay the same. They
   test the path, not the rebuilt points.

## Goals
- The report says each of the two, when it applies, next to what it concerns ("Points from" and "Accuracy").
- For 1, the report suggests rebuilding again, and the map's history remembers it across saving and opening.
- A rebuild clears 1. A check point marked after the rebuild is not named in 2.

## Not goals
- Placing check points again in the rebuilt map (a later step).
- Changing any computed figure, or refusing to make a report.

## What counts as a change of the path
Editing by hand (move, rotate, smooth, heights), Adjust, and correction to a reference trajectory, when it changes the
shape of the path. Deleting a stretch does not: what remains stays where it was. Moving the
whole map (move to control, georeferencing, change of units) does not: points and path move together.

## Approaches
- **Remember it in the map (chosen).** A flag on the rebuild record, set by whatever changes the path, and a mark on each
  sighting that existed at the time of a rebuild. Stays true however the map was changed, and survives saving.
- **Read it from the audit trail.** Nothing new to store, but the trail is a record for people, and a map may have none.
- **Always warn after a rebuild.** Very little code, but wrong for check points marked afterwards, and it cannot tell
  whether the path changed.

## Calls left open to the builder, with the choice made
- The audit trail needs no new step: it already records each change and each rebuild in order.
- ASPRS and NSSDA figures stay, with the warning beside them.
- A map rebuilt by an earlier version: its sightings count as made before the rebuild, which errs on the side of warning.
  A path change made before this version cannot be detected.

## Done when
Tests show each warning appearing and not appearing as above, the record survives saving and opening, and the guide's
report and rebuilding pages and TODO.md say what the report now does.
