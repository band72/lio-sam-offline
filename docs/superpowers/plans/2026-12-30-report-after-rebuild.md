# Survey report after rebuilding: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The survey report says when the path changed after the points were rebuilt, and when check points were marked before.

**Architecture:** `RebuildRecord` gets a flag set by whatever bends the path; `Sighting` gets a mark set by rebuilding. Both are
saved in `history.csv`. `report.cpp` turns them into two sentences.

**Tech Stack:** C++17, Eigen, GoogleTest, CMake.

**Spec:** [docs/superpowers/specs/2026-12-30-report-after-rebuild-design.md](../specs/2026-12-30-report-after-rebuild-design.md)

## Global Constraints

- Build `cmake --build build -j4` with no warnings; test `ctest --test-dir build -j4 --output-on-failure`.
- Format changed files with `clang-format-18 -i`.
- No computed figure changes, and no report is refused. ASPRS and NSSDA figures stay.
- `landmarks.csv` keeps its columns, so earlier versions still open new maps.

## Review Focus

- A map rebuilt by an earlier version: every sighting is marked, and saving and opening it again keeps the marks.
- Undo of an edit after a rebuild: the note goes away, since the flag is part of the `Map` that Undo restores.
- Rebuilding again after marking new check points: they are marked too, and the path note is cleared.
- Deleting a stretch after marking: the mark stays with its sighting although keyframes are renumbered.
- Landmarks carried from another map onto a rebuilt one: marked, as they were not picked on its points.

---

### Task 1: Remember it in the map

**Files:**
- Modify: `src/include/lio_sam_offline/landmarks.hpp`, `src/include/lio_sam_offline/map_io.hpp`, `src/include/lio_sam_offline/path_edit.hpp`
- Modify: `src/path_edit.cpp`, `src/adjustment.cpp`, `src/rebuild.cpp`, `src/map_io.cpp`, `src/landmarks.cpp`
- Test: `tests/test_survey.cpp`

**Interfaces (produces):**
- `Sighting { std::size_t keyframe; Eigen::Vector3d local; bool beforeRebuild = false; }`
- `RebuildRecord { ...; bool pathChanged = false; }` as the last member
- `void noteBent(Map& map, const std::vector<TrajectoryPoint>& before);` in `path_edit.hpp`

- [ ] **Step 1: Write the failing tests** (add `#include "lio_sam_offline/adjustment.hpp"` and `path_edit.hpp`)

```cpp
TEST(Rebuilt, RemembersThatThePathWasBent) {
  Drive d;
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  EXPECT_FALSE(moveStretch(d.map, {0, 199}, {{0, 0, 1}, {0, 0, 0}}, 0).rebuilt->pathChanged);  // moved whole
  EXPECT_FALSE(deleteStretch(d.map, {10, 20}).rebuilt->pathChanged);
  const Map bent = moveStretch(d.map, {50, 60}, {{0, 0, 1}, {0, 0, 0}}, 0);
  EXPECT_TRUE(bent.rebuilt->pathChanged);
  for (int k : {5, 60, 150, 195}) d.mark(k);
  *d.map.landmarks[1].surveyed += Vector3d(0.3, 0.2, 0.4);
  EXPECT_TRUE(adjust(d.map).map.rebuilt->pathChanged);
  const Folder f;
  saveMap(bent, f("bent"));
  EXPECT_TRUE(openMap(f("bent")).rebuilt->pathChanged);
}
TEST(Rebuilt, RemembersWhatWasMarkedBefore) {
  Drive d;
  d.mark(5, true), d.mark(60, true);
  d.map.landmarks[0].seen[0].beforeRebuild = true;
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  const Folder f;
  saveMap(d.map, f("m"));
  const Map m = openMap(f("m"));
  EXPECT_TRUE(m.landmarks[0].seen[0].beforeRebuild);
  EXPECT_FALSE(m.landmarks[1].seen[0].beforeRebuild);
  EXPECT_TRUE(carryLandmarks(d.map, m)[1].seen[0].beforeRebuild);
  // As an earlier version wrote it: the record without its last cell.
  std::string history = contents(f("m") + "/history.csv");
  const auto row = history.find("rebuilt,"), end = history.find('\n', row);
  history.replace(row, end - row, "rebuilt,all,0.05,200,0");
  std::ofstream(f("m") + "/history.csv", std::ios::binary) << history;
  for (const auto& l : openMap(f("m")).landmarks) EXPECT_TRUE(l.seen[0].beforeRebuild);
}
```

In `tests/test_rebuild.cpp`, at the end of `LeavesThePathAndTheRestAlone`: `EXPECT_TRUE(r.landmarks[0].seen[0].beforeRebuild);`

- [ ] **Step 2: Build and confirm it fails to compile** (`pathChanged` and `beforeRebuild` do not exist)

- [ ] **Step 3: Implement**
  - `noteBent`: does nothing without `map.rebuilt`. Sets `pathChanged` if, for any k ≥ 1, the pose of keyframe k relative to k−1
    differs from that in `before` by more than 1e-4 m or 1e-5 rad. This ignores moves of the whole path. Never clears it.
  - Call it in `withPath` (with `map.trajectory`) and at the end of `adjust` (likewise). Correction to a reference goes through `adjust`.
  - `rebuildMap`: after `out.map = map`, set `beforeRebuild` on every sighting; the new record has `pathChanged` false.
  - `carryLandmarks`: each carried sighting gets `beforeRebuild = to.rebuilt.has_value()`.
  - `history.csv`: the `rebuilt` row gets a sixth cell, `1` or `0`. One row `before_rebuild,<name>,<keyframe>` per marked sighting.
    When reading, handle it before the `ShapingPoint` parsing, keep the pairs, and apply them after `landmarks.csv` is read.
    A `rebuilt` row of five cells marks every sighting.

- [ ] **Step 4: Build and run** `ctest --test-dir build -j4 --output-on-failure`. Expected: all pass.

- [ ] **Step 5: Commit** "Remember what changed after a map was rebuilt"

### Task 2: Say it in the report

**Files:**
- Modify: `src/report.cpp`, `docs/guide/report.md`, `docs/guide/editing.md`, `TODO.md`
- Test: `tests/test_survey.cpp`

**Interfaces (consumes):** `RebuildRecord::pathChanged`, `Sighting::beforeRebuild` from Task 1.

- [ ] **Step 1: Write the failing test**

```cpp
TEST(Report, SaysWhatRebuildingDoesNotCover) {
  Drive d;
  d.mark(5, true), d.mark(60, true);
  const auto has = [&](const char* what) { return surveyReport(d.map, {}).find(what) != std::string::npos; };
  d.map.rebuilt = RebuildRecord{0.05, true, 200, 0};
  EXPECT_FALSE(has("changed after the points were rebuilt"));
  EXPECT_FALSE(has("not the rebuilt points"));
  d.map.rebuilt->pathChanged = true;
  d.map.landmarks[1].seen[0].beforeRebuild = true;
  EXPECT_TRUE(has("changed after the points were rebuilt"));
  EXPECT_TRUE(has("P60 was marked before the points were rebuilt"));
  d.map.landmarks[0].seen[0].beforeRebuild = true;
  EXPECT_TRUE(has("P5, P60 were marked before the points were rebuilt"));
  d.map.rebuilt.reset();
  EXPECT_FALSE(has("not the rebuilt points"));
}
```

- [ ] **Step 2: Run it and see it fail**

- [ ] **Step 3: Implement**
  - `rebuiltText`, when `pathChanged`, appends: `. The path was changed after the points were rebuilt: they moved with their
    keyframes, in blocks, and are less exactly placed than a new rebuild would make them. Rebuild from the recording again`
  - In the Accuracy section, when `map.rebuilt` and a surveyed, placed check point has a marked sighting, `warn`:
    `<names> was marked before the points were rebuilt` (`were` for several) `. The error stays with the keyframe that saw it,
    so it tests the path, not the rebuilt points.` Names joined with ", " and passed through `safe()`.

- [ ] **Step 4: Run all tests.** Expected: all pass.

- [ ] **Step 5: Documents** `report.md`: both statements, under the Trajectory row and under check points. `editing.md`: after
  the rebuild steps, say to rebuild again after changing the path, and to mark check points after rebuilding (remove and place
  again) if they are to test the points. `TODO.md`: tick the path item; in the check point item, say the report now states it
  and leave offering to place them again open.

- [ ] **Step 6: Commit** "Report: say what a rebuild does not cover"
