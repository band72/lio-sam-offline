# Board submittals

Checks a folder of submitted maps and writes a report and files for each. In the viewer: **Tools → Board submittals…**. On the
command line: `lio-sam-offline board-subs FOLDER --out RESULTS`. How to use it:
[docs/guide/board-subs.md](../../docs/guide/board-subs.md).

| File | Purpose |
|---|---|
| [submittal](submittal.hpp) | `runBoardSubs()`: goes through the folder. What is handed in, and the files made. No Qt |
| [verify](verify.hpp) | `verify()`: accuracy by ASPRS and NSSDA from the check points, and deficiencies. No Qt |
| [lines](lines.hpp) | `linesOf()`: 3D lines of walls, corners and poles. No Qt |
| [board_report](board_report.hpp) | The pages and the CSV summary. No Qt |
| [board_window](board_window.cpp) | The menu entry of the viewer |

The accuracy formulas and statements are those of the [survey report](../../src/report.cpp). Walls, corners and poles are found
as for [snapping](../snap/).
