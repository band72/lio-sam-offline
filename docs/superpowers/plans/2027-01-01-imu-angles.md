# IMU Angles Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** A click on the IMU page's car opens Angles and directions, which shows the lidar's and the IMU's axes with Roll+, Pitch+ and Yaw+ from the two rotations, as LIO-SAM's picture does.

**Architecture:** `plugins/imu-angles/angles.{hpp,cpp}` (words) and `angles_window.{hpp,cpp}` (the window and its two views), viewer code. `SettingsDialog` opens it on `ImuView::pictureClicked`; IMU visual opens from a button in it.

**Tech Stack:** C++17, Qt 5 widgets, Eigen, QtTest.

**Spec:** docs/superpowers/specs/2027-01-01-imu-angles-design.md

## Global Constraints
- US English; clang-format 18; new code under `plugins/imu-angles/`.
- Measurement axis i of the IMU in the lidar's axes = `rot.col(i)`; attitude axis i = `rpy.row(i)` (imu-vision README).
- Roll, pitch and yaw are counter-clockwise about x, y and z as seen from the arrow's tip.

## Review Focus
- The LIO-SAM example gives exactly the words in the spec.
- A matrix that is not a rotation: the window says so and draws nothing misleading.
- "IMU measures orientation" off: the attitude is not used; the window says roll and pitch come from gravity.
- The window follows edits on the page while open.
- IMU visual's Use these keeps a differing attitude row.

---

### Task 1: Angles and directions

**Files:** Create `plugins/imu-angles/angles.{hpp,cpp}`, `plugins/imu-angles/angles_window.{hpp,cpp}`, `plugins/imu-angles/README.md`. Modify `plugins/viewer/CMakeLists.txt`, `plugins/viewer/settings_dialog.{hpp,cpp}`, `plugins/imu-visual/imu_visual_dialog.cpp`, `plugins/imu-vision/imu_view.cpp` (message), `plugins/viewer/test_viewer.cpp`, `docs/guide/sensors.md`.

**Interfaces:**
```cpp
std::string measuredInWords(const Eigen::Matrix3d& rot);   // "IMU x points back; y left; z down"
std::string anglesInWords(const Eigen::Matrix3d& rpy);     // "IMU roll+ is lidar pitch+; pitch+ is lidar roll−; yaw+ is lidar yaw+"
class AnglesWindow : public QDialog {                      // objectName "imuAngles"
 public: explicit AnglesWindow(QWidget* parent = nullptr); void setMounting(const Mounting& m);
 signals: void checkAsked();                              // "Check with the recording…", objectName "checkImu"
};
```
Children: `anglesWords` (QLabel), `anglesPicture` (the views). Page button `lioSamExample`.

- [ ] Step 1: failing viewer tests `anglesInWordsFollowTheRotations` (identity → "roll+ is lidar roll+…"; LIO-SAM rpy → "IMU roll+ is lidar pitch+; pitch+ is lidar roll−; yaw+ is lidar yaw+"; LIO-SAM rot → "IMU x points back; y left; z down") and `anglesWindowShowsTheLioSamExample` (click `lioSamExample` → both rows exact; emit `pictureClicked` → `imuAngles` visible with those words; type identity into the attitude row → words follow; orientation off → words say roll and pitch come from gravity; `checkImu` without a recording → `imuVisualMessage`). Update `solvesTheImuFromTheRecording` to open IMU visual through `checkImu`, and add: with the LIO-SAM attitude on the page, Use these keeps `extrinsicRPY`.
- [ ] Step 2: build → compile failure.
- [ ] Step 3: implement.
- [ ] Step 4: run the new and the IMU tests → PASS.
- [ ] Step 5: docs, format, US spelling, links, full suite → all pass.
- [ ] Step 6: commit.
