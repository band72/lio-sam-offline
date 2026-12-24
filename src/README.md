# src/

liblio_sam: the four LIO-SAM stages refactored into plain C++ classes with no ROS dependency.

So far: file handling (config, bags, maps) and three SLAM stages: image projection, feature
extraction and map optimization. IMU preintegration and loop closure are still to come; see [../TODO.md](../TODO.md).
