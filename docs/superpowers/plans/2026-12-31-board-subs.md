# board-subs Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans. Steps use checkbox (`- [ ]`) syntax.

**Goal:** `board-subs` checks a folder of submittals and writes reports and files.
**Architecture:** `plugins/board-subs/` builds on the map, report, advice and snap code; no Qt except one window file.
**Spec:** [design](../specs/2026-12-31-board-subs-design.md)

## Global Constraints
- ASPRS Edition 2, Version 2 (2024) and NSSDA only; reuse the wording and formulas of src/report.cpp.
- The input folder is never written to. Linux. clang-format 18. All tests pass.

## Review Focus
- A submittal that cannot be opened: listed as failed, the others still run.
- An output folder inside the input, or already holding files: refused, or not read as a submittal.
- Map not in survey coordinates: "not verified", no crash.
- A check point that shaped the path: excluded and said so.
- A map of millions of points: finishes in minutes.

### Task 1: 3D edges and lines
**Files:** create plugins/snap/shapes.hpp, plugins/board-subs/lines.{hpp,cpp}; modify plugins/snap/snap.cpp, CMakeLists.txt; test tests/test_board_subs.cpp
**Interfaces:** `struct Segment { Eigen::Vector3d a, b; SegmentKind kind; }; enum class SegmentKind { Ground, Top, Corner, Pole };`
`std::vector<Segment> linesOf(const MapCloud&)`; `void writeLines(const std::vector<Segment>&, const Eigen::Vector3d& origin, int epsg, const std::string& path)`
- [ ] Test: a synthetic house corner of 6 m walls, 4 m high and a pole on ground give a corner edge within 5 cm from 0 to 4 m, two ground lines, two top lines, one pole line; the PLY says `element edge`. Open ground gives none.
- [ ] Implement, run, commit

### Task 2: Verify accuracy and deficiencies
**Files:** create plugins/board-subs/verify.{hpp,cpp}; modify src/report.cpp, report.hpp (make horizontal95 and the ASPRS class public)
**Interfaces:** `struct Criteria { double targetH, targetV, surveyH, surveyV; }` (metres, 0 unknown);
`struct Deficiency { std::string what, where, advice; };`
`struct Verification { Accuracy check, control; std::optional<int> classH, classV; double nssdaH, nssdaV; Verdict verdict; std::vector<PointResult> points; std::vector<Deficiency> deficiencies; };`
`Verification verify(const Map&, const std::vector<Landmark>& submitted, const Criteria&)`
- [ ] Tests: known offsets give RMSE, class and NSSDA by hand; target met and missed; no check points gives NotVerified; a check point that was used is excluded; CSV differing by 1 cm is a deficiency; an unmarked corner within 0.5 m is found, one 2 m off is not.
- [ ] Implement, run, commit

### Task 3: Folder run, completeness, reports
**Files:** create plugins/board-subs/submittal.{hpp,cpp}, board_report.{hpp,cpp}
**Interfaces:** `std::vector<std::string> submittalsIn(const std::string& folder)`; `std::vector<Item> completeness(const std::string& folder, const std::string& mapFolder)`;
`Summary runBoardSubs(const std::string& in, const std::string& out, progress)`
- [ ] Tests: a folder with two submittals and a broken one gives three rows in summary.csv, the broken one "failed", the files listed in the spec, the input unchanged byte for byte; an output folder that holds files is refused.
- [ ] Implement, run, commit

### Task 4: Command line and viewer
**Files:** modify apps/main.cpp, plugins/viewer (menu, CMake); create plugins/board-subs/board_window.cpp
- [ ] Viewer test: the menu entry exists and `runBoardSubsAt(in, out)` finishes and writes summary.html. CLI run on the corner dataset.
- [ ] Implement, run, commit

### Task 5: Documentation
**Files:** docs/guide/board-subs.md, guide.qrc, help_window.cpp, submittals pages, plugins/board-subs/README.md, TODO.md
- [ ] Write; help tests pass; commit
