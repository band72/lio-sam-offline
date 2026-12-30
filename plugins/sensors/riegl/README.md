# RIEGL: not supported

**RIEGL's file formats are proprietary and will not be supported** (decided 2026-12-28). `.rxp` and `.rdbx` files can only be read
with RIEGL's own libraries, RiVLib and RDBLib. Those are not part of this project, of its source code or of any ready-made
version, and no reader for them is planned.

Choosing a RIEGL scanner stops with an error. It does not guess, because the result would look like a map and be wrong.

**The scans do not suit this method either.** LIO-SAM works out movement by matching each scan with the ones before it. That needs
a scanner that sees the same surroundings many times a second, on several rings at once.

- **VZ series (tripod):** makes one detailed scan while standing still, then is carried to the next place. There is no
  movement to follow during a scan.
- **VUX and miniVUX (vehicle, drone, aircraft):** measure one line at a time. A line does not overlap the one before it, so
  there is nothing to match.

**What to use instead.** RIEGL's own software makes point clouds from these scanners. [PDAL](https://pdal.org), an open-source
program, can convert [`.rdbx`](https://github.com/PDAL/PDAL/tree/master/plugins/rdb) and
[`.rxp`](https://github.com/PDAL/PDAL/tree/master/plugins/rxp) files to LAS. For that, you must build PDAL from source with RIEGL's
libraries, which need an account on RIEGL's website. LIO-SAM Viewer does not open LAS files.
