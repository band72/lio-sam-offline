# src/

liblio_sam: the four LIO-SAM stages refactored into plain C++ classes with no ROS dependency.

So far: file handling (config, bags, maps) and all four SLAM stages, joined by `Mapper`,
and drift correction with landmarks (`adjust`). Loop closure is still to come; see [../TODO.md](../TODO.md).
