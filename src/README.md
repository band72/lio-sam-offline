# src/

liblio_sam: the four LIO-SAM stages refactored into plain C++ classes with no ROS dependency.

So far: file handling (config, bags, maps) and the first two SLAM stages, image projection and feature
extraction. IMU preintegration and map optimization are still to come; see [../TODO.md](../TODO.md).
