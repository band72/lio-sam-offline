# src/

liblio_sam: the four LIO-SAM stages refactored into plain C++ classes with no ROS dependency.

So far: file handling (config, bags, maps) and all four SLAM stages, joined by `Mapper`,
loop closure, and drift correction with landmarks (`adjust`). Next steps are in [../TODO.md](../TODO.md).

## Movement during a scan

A scan takes about 0.1 s, so a moving sensor sees each point from a slightly different place. Every point is moved to
where it would have been seen at the start of the scan. The rotation comes from the gyroscope, as in LIO-SAM-V2. Unlike
LIO-SAM-V2, travel is corrected too, with the mean velocity that `ImuPreintegration` predicts for the scan: at walking
speed it is about 12 cm per scan. Until a velocity is known (the first two scans, and after losing track), only rotation
is corrected.

## Loop closure

When a new keyframe is near one at least `historyKeyframeSearchTimeDiff` seconds older, its scan is matched to the
older part of the map. A good match corrects the whole path. It differs from LIO-SAM-V2 in three ways:

- **When it searches** depends on recording time, not the computer's clock, so results are repeatable.
- **Matching** starts wide and coarse and ends with a fine fit to walls and ground. It refuses places such as bare
  corridors, where the scan would fit anywhere along them.
- **Accepting** needs 70% of the scan to lie within 0.5 m of the older map. LIO-SAM-V2 averages the distance of all
  points, so ground seen for the first time counts against a correct match; on the campus bag it rejected every loop.
  `historyKeyframeFitnessScore` still applies, but only to the part both visits saw.

Set `loopClosureEnableFlag: false` to turn it off.

`loopClosureForce: true` (not in LIO-SAM-V2) joins the end of the path to its start once the recording has been read.
Scans from the last 5 m are matched to the first 25 m, both from where they seem to be and from the start itself, and
55% overlap is enough. If none match, the last position is put on the first. The link is much firmer than the steps
along the path, because a single link with the same noise as `n` steps would leave 1/(n + 1) of the gap open.

The same matching measures the misclosure after every complete run, without changing anything. An error above 10% of the
path (and 3 m) is taken for a different place that looks alike. `misclosureDistribute: true` subtracts `misclosure` times distance
travelled over total distance from each keyframe's position (the compass rule).
