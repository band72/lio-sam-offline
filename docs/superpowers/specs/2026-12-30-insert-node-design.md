# Trajectory editor: insert a node where a scan was taken

Date: 2026-12-30. Approach chosen in conversation; this document awaits approval.

## Intent
Nodes are the keyframes, about 1 m apart. To correct a spot between two of them, the user adds a node at a scan taken there.
The map records where the scanner was at every scan, so the node has that scan's time, position and tilt.

## What the user does
- In the trajectory editor, scans between nodes show as small ticks on the path.
- Click a tick to choose it, then **Insert node**. It becomes a node: drag it, type its coordinates, undo, as with any other.
- Inserting alone changes neither the path nor any point.

## How it behaves
- A new node has no map points of its own. Moving it moves the neighbouring nodes, and their points, as far as **Blend**
  reaches. With Blend 0 no point moves until **Rebuild from recording**, which places every scan along the new path.
- The new node lies where Rebuild would put that scan, so a rebuild before any drag gives the same result as without it.
- **Delete node** on a node without points removes just the node and keeps its scan, undoing the insertion. It does not
  remove the neighbouring scans, as deleting an ordinary node does.
- Landmarks, loop links and the scans keep pointing at the same places although nodes are renumbered.
- The insertion is saved with the map and written to the audit trail. It does not count as editing the path by hand;
  dragging the node does.
- The accuracy estimated by Adjust is dropped until the next Adjust, as none exists for the new node.
- A map that did not record its scans shows no ticks and says to process the recording again.

## Not goals
- Adding the scan's points when inserting (approach B below), inserting several at once, going to a scan by time, and
  inserting on the command line or in the 3D views.

## Approaches
- **A. Blend, then rebuild (chosen).** The node is a handle on the path. Small, and needs no recording until the rebuild.
- **B. Read the scan's points from the recording on insertion.** They move at once, for lining up by eye, but the recording
  must be loaded at every insertion. It can be added to A later.

## Done when
Tests show: inserting leaves path, points and rebuild places unchanged; the new node can be dragged, saved, opened, adjusted
and deleted; renumbered landmarks still point at the same places. The editing guide describes it.
