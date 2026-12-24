# Landmarks and Adjust Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Correct map drift with landmarks, and export trajectory and landmarks.

**Architecture:** Map folders gain point counts per keyframe, so the map can be rebuilt when poses move. `adjust()` solves a GTSAM pose graph of keyframe-to-keyframe motion plus landmark sightings. The viewer adds a landmark panel over these functions.

**Tech Stack:** C++17, GTSAM 4.2, PCL 1.14, Qt 5.15, VTK 9.1, GTest

**Spec:** `docs/superpowers/specs/2026-12-23-landmarks-adjust-design.md`

## Global Constraints
- Linux only; no ROS. `-Wall -Wextra -Werror`.
- Never write into a folder that has files; never replace a file until the new one is complete.
- All logic in `liblio_sam`; the viewer only calls it.

## Review Focus
- UTM coordinates (6-7 digits): millimetres survive adjusting, saving and reopening (Task 2).
- Map folder without `keyframes.csv`, or with counts that do not match the cloud: opens, but landmarks are refused with a reason (Task 1).
- CSV with a header, Windows line endings or a malformed number: read, or refused naming the line (Task 1).
- Landmarks that cannot fix the map (one surveyed, or two at one spot): refused with what is needed (Task 2).
- A drag to turn the view must not place a landmark (Task 3).

### Task 1: Landmarks and map folder
**Files:** Create `src/landmarks.cpp`, `src/include/lio_sam_offline/landmarks.hpp`, `tests/test_landmarks.cpp`. Modify `map_io.{hpp,cpp}`, `mapper.cpp`, `CMakeLists.txt`.

**Interfaces, produces:**
- `TrajectoryPoint` gains `Eigen::Vector3d rollPitchYaw`
- `Map` gains `std::vector<KeyframeSize> sizes` (`corners`, `surfaces`), `std::vector<Landmark> landmarks`, `std::optional<Eigen::Vector3d> origin` (set: the map is in survey coordinates minus this)
- `Landmark{std::string name; std::vector<Sighting> seen; std::optional<Eigen::Vector3d> surveyed}`, `Sighting{std::size_t keyframe; Eigen::Vector3d local}`
- `Sighting sightingOf(const Map&, std::size_t point)`, `Eigen::Vector3d positionOf(const Map&, const Sighting&)`
- `std::vector<Landmark> readLandmarks(path)`, `void writeLandmarks(const Map&, path)`, `void addSurveyed(std::vector<Landmark>&, const std::vector<Landmark>& from)`
- `void exportTrajectory(const Map&, path)`, `void saveMap(const Map&, dir)`

- [ ] Failing tests: a saved mapper folder reopens with sizes that add up to the cloud; a sighting of every point maps back onto it within 1e-4 m; missing or mismatched counts leave `sizes` empty and `sightingOf` throws; CSV cases from Review Focus; landmarks and origin survive `saveMap`/`openMap`; the trajectory CSV has the header `time,x,y,z,roll,pitch,yaw` and adds the origin
- [ ] Implement; all tests pass; commit

### Task 2: Adjust
**Files:** Create `src/adjustment.cpp`, `src/include/lio_sam_offline/adjustment.hpp`, `tests/test_adjustment.cpp`.

**Interfaces, produces:** `Adjustment adjust(const Map&)` with `Map map`, `std::vector<LandmarkError> errors` (`name`, `before`, `after`), `double largestMove`

**Decided values:** motion noise 0.02·√d m and 0.005·√d rad, d = step length + turn + 0.05; sighting 0.05 m; surveyed 0.01 m; first keyframe's roll and pitch 0.02 rad. The origin is zero below 10 km, otherwise the first landmark's coordinates rounded to 100 m.

- [ ] Failing tests on a synthetic drifting loop: surveyed landmarks bring held-back points from over 1 m error to under 0.2 m; one landmark seen twice closes the loop; UTM precision; refusals; the input is unchanged; same result every time
- [ ] Implement; all tests pass; commit
- [ ] Real check: use GPS at a few keyframes as surveyed landmarks on the campus map, and measure the error at the other fixes before and after

### Task 3: Viewer
**Files:** Modify `scene.{hpp,cpp}`, `main_window.{hpp,cpp}`, `test_viewer.cpp`, `plugins/viewer/README.md`; create `landmark_panel.{hpp,cpp}`.

**Interfaces, produces:** `Scene::pick(int x, int y) -> std::optional<std::size_t>`, `Layer::Landmarks`; `MainWindow::addLandmark(point, name, surveyed)`, `importLandmarksFrom`, `adjustMap`, `resetMap`, `saveMapTo`, `exportTrajectoryTo`, `exportLandmarksTo`

- [ ] Failing tests: add, adjust, reset, save, reopen and export through the window; buttons enabled only when usable; a click picks the point under it, a drag picks nothing
- [ ] Implement; tests pass; check by screenshot on the campus map; commit

### Task 4: Documentation
- [ ] Update `README.md`, `TODO.md` and the folder READMEs; commit
