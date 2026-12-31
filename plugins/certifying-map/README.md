# Certifying map

Checks a folder of submitted maps and writes a report and files for each. A submittal with only a LAS or LAZ is measured by
[certifying-cloud](../certifying-cloud/). In the viewer: **Tools → Certifying map…**. On the
command line: `lio-sam-offline certifying-map FOLDER --out RESULTS`. How to use it:
[docs/guide/certifying-map.md](../../docs/guide/certifying-map.md).

| File | Purpose |
|---|---|
| [submittal](submittal.hpp) | `runCertifyingMap()`: goes through the folder. What is handed in, and the files made. No Qt |
| [verify](verify.hpp) | `verify()`: accuracy by ASPRS and NSSDA from the check points, and deficiencies. No Qt |
| [lines](lines.hpp) | `linesOf()`: 3D lines of walls, corners and poles. No Qt |
| [board_report](board_report.hpp) | The pages and the CSV summary. No Qt |
| [certifying_window](certifying_window.cpp) | The menu entry of the viewer |

The accuracy formulas and statements are those of the [survey report](../../src/report.cpp). Walls, corners and poles are found
as for [snapping](../snap/).
