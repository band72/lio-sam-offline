# Trajectory

Trajectories from anywhere: reading, writing, comparing, and correcting a map's path to a better one.

| File | Purpose |
|---|---|
| [track](track.hpp) | A trajectory, its clock and its coordinate frame; the path of a map as one, by keyframe, scan or rate |
| [track_file](track_file.hpp) | Files of other programs |
| [track_check](track_check.hpp) | Difference from a reference, time offset, correction, and checks of the path itself |
| [point_errors](point_errors.hpp) | How far the scans are from the surveyed points, along the path |
| [track_graph](track_graph.hpp) | Draws up to three lines along the path. Qt; part of the viewer |
| [trajectory_panel](trajectory_panel.hpp) | The panel with graph, positions and checks. Qt; part of the viewer |
| [trajectory_dialogs](trajectory_dialogs.hpp) | Asks what a file does not say. Qt; part of the viewer |

How to use it: [docs/guide/trajectory.md](../../docs/guide/trajectory.md).

## Conventions
- `Track` holds metres, radians, and yaw counter-clockwise from east; heights as in the file. Clocks stay as read until
  `useUnixTime()`.
- SBET headings are clockwise from true north and reduced by the wander angle. We write a wander angle of 0, and
  velocities as north, west, up. Programs disagree about those, so they are ignored when reading.
- SMRMSG holds RMS errors: north, east and down in metres, angles in arc-minutes.

## How the correction works
`correct()` gives [`adjust()`](../../src/include/lio_sam_offline/adjustment.hpp) the reference at every keyframe as a known position.

- **Errors that wander.** Neighbouring GNSS positions are wrong in the same direction. So besides its own noise, each has a
  shared error that changes over about 30 s. Without that, hundreds of positions would promise millimetres.
- **Wrong positions.** Large residuals lose their weight (Geman-McClure), at first with a wide limit that then narrows. That can
  still accept a few wrong positions in the middle of a bad stretch, so each such group is tried without, and left out if the whole fits
  better that way.
- **Accuracy** of each keyframe comes from the marginals of the solution. It is as true as the accuracy given for the input.

Tests: [test_track.cpp](../../tests/test_track.cpp), [test_track_file.cpp](../../tests/test_track_file.cpp),
[test_track_check.cpp](../../tests/test_track_check.cpp), and the viewer's tests.
