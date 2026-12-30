# Insert a trajectory node at a scan: Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** In the trajectory editor, click a scan between two nodes and make it a node.

**Architecture:** A node is a keyframe. `insertNode` turns one entry of `map.scans` into a keyframe with no points, and
re-expresses the scans around it so that every scan stays exactly where Rebuild puts it. The viewer draws the other scans as
ticks and gets an Insert node button.

**Tech Stack:** C++17, Eigen, Qt, VTK, GoogleTest, QtTest.

**Spec:** [docs/superpowers/specs/2026-12-30-insert-node-design.md](../specs/2026-12-30-insert-node-design.md)

## Global Constraints

- Build `cmake --build build -j4` with no warnings; test `ctest --test-dir build -j4 --output-on-failure`.
- Format changed C++ with clang-format 18 (`/tmp/claude-1000/s/898302869612/scratchpad/fmt/bin/clang-format -i`; CI checks it).
- Inserting changes no point, no node's pose and no scan's place. It is not "edited by hand".
- Editor (top view) only; no command line, no points read from the recording.

## Review Focus

- A scan before the first or after the last node in a group, and in the tail after the final node: inserted like any other.
- A second node inserted between an inserted node and its neighbour: places still unchanged.
- A keyframe scan chosen (already a node): refused, and no tick is shown for it.
- Zoomed out, where ticks lie under nodes: a click chooses the node, never the tick.
- Undo after inserting, then another insert: the chosen scan number must not be stale.

---

### Task 1: Insert and remove a node in the map

**Files:**
- Modify: `src/include/lio_sam_offline/path_edit.hpp`, `src/path_edit.cpp`, `src/rebuild.cpp`, `src/audit.cpp`
- Test: `tests/test_path_edit.cpp`

**Interfaces (produces):**
```cpp
// Where each entry of map.scans is, in the map's coordinates: what Adjust moved the next keyframe otherwise is shared out.
std::vector<Eigen::Isometry3d> scanPoses(const Map& map);
bool isNode(const Map& map, std::size_t scan);           // this scan is a keyframe already
Map insertNode(const Map& map, std::size_t scan);        // the new keyframe is number scans[scan].after + 1
bool isInsertedNode(const Map& map, std::size_t node);   // no points, not the first, and its scan is recorded
Map removeNode(const Map& map, std::size_t node);        // undoes insertNode; scans stay where they are
```

- [ ] **Step 1: Write the failing tests** (add `#include <algorithm>`)

```cpp
namespace {
// straight(), with four scans along each metre, the last of them the next keyframe's own.
Map scanned() {
  Map m = straight();
  for (std::size_t k = 0; k < m.trajectory.size(); ++k) m.trajectory[k].timeNs = std::int64_t(k) * 1000000000;
  for (std::size_t k = 0; k + 1 < m.trajectory.size(); ++k)
    for (int j = 1; j <= 4; ++j) {
      Eigen::Isometry3d rel = m.trajectory[k].transform().inverse() * m.trajectory[k + 1].transform();
      if (j < 4) rel = Eigen::Translation3d(j / 4.0, 0.1, 0) * Eigen::Isometry3d::Identity();
      m.scans.push_back({std::int64_t(k) * 1000000000 + j * 250000000, std::uint32_t(k), rel});
    }
  return m;
}
void expectSamePlaces(const Map& a, const Map& b) {
  const auto x = scanPoses(a), y = scanPoses(b);
  ASSERT_EQ(x.size(), y.size());
  for (std::size_t i = 0; i < x.size(); ++i) ASSERT_LT((x[i].matrix() - y[i].matrix()).norm(), 1e-9) << i;
}
}  // namespace

TEST(PathEdit, InsertsANodeAtAScanAndMovesNothing) {
  Map m = scanned();
  m.trajectory[11].position.z() += 0.4;  // as if Adjust had moved it otherwise than node 10
  m.landmarks = {{"A", {sightingOf(m, 50)}, {}}};
  m.loops = {{60, 5}};
  m.unadjusted = m.trajectory;
  const std::size_t scan = 41;  // the second scan after node 10
  const Map out = insertNode(m, scan);
  ASSERT_EQ(out.trajectory.size(), 102u);
  EXPECT_EQ(out.trajectory[11].timeNs, m.scans[scan].timeNs);
  EXPECT_LT((out.trajectory[11].position - scanPoses(m)[scan].translation()).norm(), 1e-9);
  EXPECT_EQ(out.sizes[11].corners + out.sizes[11].surfaces, 0u);
  EXPECT_EQ(out.cloud->size(), m.cloud->size());
  EXPECT_EQ(out.unadjusted.size(), 102u);
  EXPECT_EQ(out.loops[0].now, 61u);
  EXPECT_EQ(out.loops[0].before, 5u);
  EXPECT_EQ(out.landmarks[0].seen[0].keyframe, 51u);
  EXPECT_LT((positionOf(out, out.landmarks[0].seen[0]) - positionOf(m, m.landmarks[0].seen[0])).norm(), 1e-9);
  EXPECT_FALSE(out.history.edited);
  EXPECT_TRUE(isNode(out, scan));
  EXPECT_TRUE(isInsertedNode(out, 11));
  EXPECT_FALSE(isInsertedNode(out, 10));
  expectSamePlaces(m, out);
  expectSamePlaces(m, insertNode(out, 40));  // a second one beside it
}
TEST(PathEdit, RemovingAnInsertedNodeGivesBackThePath) {
  const Map m = scanned(), in = insertNode(m, 41), out = removeNode(in, 11);
  ASSERT_EQ(out.trajectory.size(), 101u);
  EXPECT_EQ(out.scans.size(), m.scans.size());
  EXPECT_EQ(out.sizes.size(), 101u);
  expectSamePlaces(m, out);
  EXPECT_THROW(removeNode(m, 11), std::runtime_error);  // an ordinary node
}
TEST(PathEdit, RefusesToInsertWhereItCannot) {
  const Map m = scanned();
  EXPECT_THROW(insertNode(m, 3), std::runtime_error);  // node 1's own scan
  EXPECT_THROW(insertNode(m, m.scans.size()), std::runtime_error);
  EXPECT_THROW(insertNode(straight(), 0), std::runtime_error);  // no scans recorded
}
TEST(PathEdit, AnInsertedNodeCanBeMovedSavedAndAdjusted) {
  const Map in = insertNode(scanned(), 41);
  const Map moved = moveStretch(in, {11, 11}, {{0, 1, 0}, {0, 0, 0}}, 2);
  EXPECT_NEAR(moved.trajectory[11].position.y() - in.trajectory[11].position.y(), 1, 1e-9);
  EXPECT_GT(moved.trajectory[10].position.y() - in.trajectory[10].position.y(), 0.1);
  const auto to = fs::temp_directory_path() / ("lio_insert_" + std::to_string(platform::processId()));
  fs::remove_all(to);
  saveMap(moved, to.string());
  const Map again = openMap(to.string());
  fs::remove_all(to);
  EXPECT_EQ(again.trajectory.size(), 102u);
  EXPECT_EQ(again.scans.size(), moved.scans.size());
  EXPECT_EQ(again.sizes.size(), 102u);
  EXPECT_NO_THROW(adjust(again));
}
```

Includes for the last: `<filesystem>`, `"../src/platform.hpp"`, `"lio_sam_offline/adjustment.hpp"`, `namespace fs = std::filesystem;`.
If `adjust` refuses a map with no landmarks, give it two surveyed landmarks as `test_adjustment.cpp` does.

- [ ] **Step 2: Build; expect compile errors naming `scanPoses`, `insertNode`**

- [ ] **Step 3: Implement in `src/path_edit.cpp`**
  - `scanPoses`: move the per-group sharing out of `placesOf` (`src/rebuild.cpp`) here and have `placesOf` call it, so there is one rule.
    A group's last scan is the next keyframe's own when their times differ by less than 1 µs; its pose is then that keyframe's.
  - `insertNode`: refuse without sizes or scans, for a number past the end, or for `isNode`. Take `P = scanPoses(map)` first.
    New node at `k + 1`: `P[scan]`, `timeNs`, `time = timeNs * 1e-9`, sizes `{0, 0}`. In group k, scans up to and including `scan`
    stay at `after = k` with `pose = path[k]⁻¹ P[j]`; later ones get `after = k + 1`, `pose = node⁻¹ P[j]`. Later groups: `after + 1`.
  - Renumber sightings and loop links above k. `unadjusted`: insert `unadjusted[k] · (path[k]⁻¹ node)` with the node's times.
    Clear `accuracy`. Leave `history`, `rebuilt`, `cloud` alone.
  - `removeNode`: refuse unless `isInsertedNode`. The reverse: merge groups k−1 and k with `pose = path[k−1]⁻¹ P[j]`, erase the node,
    move its sightings to k−1 (`local = path[k−1]⁻¹ path[k] local`), drop its loop links, renumber, clear `accuracy`.
  - `titleOf` in `src/audit.cpp`: `{"insert", "Node inserted"}`, `{"remove-node", "Inserted node removed"}`. Neither is `isByHand`.

- [ ] **Step 4: Run all tests; expect all to pass**

- [ ] **Step 5: Commit** "Insert a node into the path where a scan was taken"

### Task 2: Ticks and Insert node in the editor

**Files:**
- Modify: `plugins/viewer/scene.hpp`, `scene.cpp`, `node_panel.hpp`, `node_panel.cpp`, `main_window.hpp`, `main_window.cpp`,
  `trajectory_editor.cpp`, `docs/guide/editing.md`, `docs/guide/viewer.md`, `TODO.md`
- Test: `plugins/viewer/test_viewer.cpp`

**Interfaces:**
- Consumes: Task 1.
- Produces: `Scene::setScans(const std::vector<Eigen::Vector3d>&)`; `Scene::onScan(std::function<void(std::size_t)>)`, the number in
  that list; `NodePanel::insertRequested()`; `NodePanel::setScan(const QString& about)`, empty for none;
  `MainWindow::selectScan(std::size_t scan)`, `insertNodeThere()`, `std::optional<std::size_t> selectedScan() const`, both numbers
  in `map_.scans`.

- [ ] **Step 1: Write the failing test** `insertsANodeAtAScan`, after `trajectoryEditorMovesNodes`, using its set-up. First check
  `driftedFolder()` records scans; if not, give the map some between its nodes before saving it.

```cpp
    // Close in, a click on a tick chooses that scan, and Insert node makes it a node.
    auto* insert = w.findChild<QPushButton*>("insertNode");
    QVERIFY(!insert->isEnabled());
    const std::size_t nodes = w.map().trajectory.size(), points = w.map().cloud->size();
    const auto place = scanPoses(w.map())[scan].translation();
    drag(mouse, s.toPixels(place), s.toPixels(place));
    QCOMPARE(w.selectedScan(), std::optional<std::size_t>(scan));
    QVERIFY(insert->isEnabled());
    QCOMPARE(result(w, [&] { insert->click(); }), QString());
    QCOMPARE(w.map().trajectory.size(), nodes + 1);
    QCOMPARE(w.map().cloud->size(), points);
    QCOMPARE(w.selectedNode(), std::size_t(w.map().scans[scan].after) + 1);
    QVERIFY(!w.selectedScan() && !insert->isEnabled() && !w.windowTitle().contains("path edited"));
    // Delete node takes just that node away again.
    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("deleteNode")->click(); }), QString());
    QCOMPARE(w.map().trajectory.size(), nodes);
    QCOMPARE(w.map().scans.size(), scans);
```

- [ ] **Step 2: Run `ctest --test-dir build -R viewer --output-on-failure`; expect failure**

- [ ] **Step 3: Implement**
  - Scene: a `scans_` actor of smaller points, shown as `nodes_` is. `grab()` takes a scan only if no node is within reach; letting
    go without having moved calls `onScan`.
  - Editor: pass the poses of the scans that are not nodes to `setScans`, keeping their numbers; refresh after every change of the
    map. Choosing a scan marks it and shows "Scan at %1 s" (from the first node's time); choosing a node, undo or a new map clears it.
  - Button "Insert node", object name `insertNode`, tip "Make the chosen scan a node". `changePath` gains `bool shapes = true`;
    insertion passes false so `edited_` and `adjusted_` stay. Audit step `insert`, "Node %1 at %2 s".
  - `deleteNode`: `removeNode` (step `remove-node`) if `isInsertedNode`, else `deleteStretch` as now.
  - Opening the editor on a map with sizes but no scans: status "Trajectory editor: this map did not record its scans. Process the
    recording again to insert nodes."

- [ ] **Step 4: Run all tests; expect all to pass**

- [ ] **Step 5: Documents** `editing.md` "Edit single nodes": the ticks, Insert node, that the node has no points (Blend, then
  Rebuild), and what Delete node does to it. `viewer.md` Trajectory editor: one sentence. `TODO.md`: ticked line under
  "Landmarks and path editing", and an open one for reading the scan's points on insertion.

- [ ] **Step 6: Commit** "Trajectory editor: insert a node at a scan"
