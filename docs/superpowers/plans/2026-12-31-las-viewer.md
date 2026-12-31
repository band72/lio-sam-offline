# las-viewer Implementation Plan

**Goal:** open and view `.las` and `.laz` files.
**Architecture:** `src/las_read.cpp` reads into a `Map` without a path; the viewer treats a map with `las` set as view only.
**Spec:** [design](../specs/2026-12-31-las-viewer-design.md)

## Global Constraints
- The file is never written to. At most 20,000,000 points are drawn. Linux. clang-format 18. All tests pass.

## Review Focus
- A truncated, empty or wrong file: a message, no crash.
- A file with tens of millions of points: opens, and the window still responds.
- Nothing that changes or writes a map can be used on a view-only one, also by shortcut.
- Opening a normal map after a LAS file: everything works again.
- Coordinates far from zero, in feet: no lost precision, heights right.

---

### Task 1: Reader
**Files:** create src/las_read.cpp, src/include/lio_sam_offline/las_read.hpp; modify CMakeLists.txt, plugins/georeference/coordinates.{hpp,cpp}; test tests/test_las_read.cpp
**Interfaces:** `struct LasInfo { std::uint64_t total, noise; std::size_t every; std::vector<std::uint8_t> classes; std::vector<std::array<std::uint8_t,3>> colors; std::string system, note; };`
`Map openLas(const std::string& path, std::size_t mostPoints = 20'000'000)` — cloud local to `origin` in metres, intensity, `units`,
`las` (a `std::shared_ptr<const LasInfo>` member of Map). `LinearUnits linearUnitsOf(const std::string& wkt)` {horizontal, vertical metres; name}.
- [ ] Tests: LAS written by exportLas reads back to 1 mm with its units; LAZ written by laz-perf likewise; US-feet WKT; thinning 1 in k with the count; noise left out; no system gives a note; longitude/latitude refused; truncated and non-LAS files throw.
- [ ] Implement, run, commit

### Task 2: Viewer
**Files:** modify plugins/viewer (main_window, main_menu, scene), test_viewer.cpp
**Interfaces:** consumes openLas and Map::las.
- [ ] Tests: menu entry; opening a LAS shows its points and says view only; save, export, landmarks, adjust, audit are off; measuring works and is in feet for a feet file; Class and File colour appear only when the file has them; a normal map afterwards is fully usable.
- [ ] Implement, run, commit

### Task 3: Docs and a real file
**Files:** docs/guide/viewer.md, files.md, README.md, TODO.md
- [ ] Time opening, hovering and measuring on the user's USGS tile (read only); fix what is too slow; write; commit
