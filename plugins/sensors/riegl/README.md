# RIEGL: not supported yet

Choosing a RIEGL scanner stops with an error. It does not guess, because the result would look like a map and be wrong.

**Why.** LIO-SAM works out movement by matching each scan with the ones before it. That needs a scanner that sees the same
surroundings many times a second, on several rings at once.

- **VZ series (tripod):** makes one detailed scan while standing still, then is carried to the next place. There is no
  movement to follow during a scan. Those scans need registration, which is a different method.
- **VUX and miniVUX (vehicle, drone, aircraft):** measure one line at a time. A line does not overlap the one before it, so
  there is nothing to match. These systems get their path from GNSS and an IMU, processed in the maker's own software.

**What could be added.** Both need a file reader first (`.rxp`, `.rdbx`, or an export such as LAS).

- VZ: register the scans to each other, or to a map made with another scanner, then combine them.
- VUX: place the points along a path that has already been processed, without SLAM.

**What we need to start:** the exact model, the file format you record or export, and a short sample.
