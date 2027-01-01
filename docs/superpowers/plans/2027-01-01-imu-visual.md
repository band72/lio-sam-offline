# IMU Visual Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A click on the IMU page's car opens IMU visual, which solves `extrinsicRot` and `extrinsicRPY` from the recording's IMU and puts them on the page.

**Architecture:** The solving (read the IMU topic, find the still and pulling-away stretches, solve the rotation) is library code in `plugins/imu-visual/imu_solve.{hpp,cpp}`, tested in `tests/test_imu_visual.cpp`. The window `plugins/imu-visual/imu_visual_dialog.{hpp,cpp}` is viewer code; it reuses the imu-vision car picture, which gains an optional acceleration arrow and a `clicked()` signal.

**Tech Stack:** C++17, Eigen, Qt 5 widgets, GoogleTest, QtTest.

**Spec:** docs/superpowers/specs/2027-01-01-imu-visual-design.md

## Global Constraints
- New feature code lives under `plugins/imu-visual/`; small additions to `plugins/imu-vision/` and `plugins/viewer/` only for wiring.
- US English in every label, message, comment and doc (`python3 .claude/skills/american-english/us_english.py`).
- clang-format 18 clean (`$S/fmt/bin/clang-format`).
- `extrinsicRot` rows = forward, left, up in IMU axes; `extrinsicRPY` = its transpose.
- Read at most 120 s of IMU time. Still = earliest calm 1 s window with a push after it. Pull = first 1 s stretch after still whose smoothed push across gravity exceeds 0.3 m/s² and holds. Round offered when both directions are within 10° of an axis.

## Review Focus
- A recording whose IMU reports g (`imuAccelerationInG`): readings multiplied by the page's gravity before solving.
- A recording that never moves: "no push found" message, no matrix offered, Use these disabled.
- The car picture's drag and double-click still turn and reset the view and never open the window.
- No recording imported: the click opens a message, not an empty window.
- Rounded matrices come out exact (0, 1, -1, no -0) so the page shows clean numbers.

---

### Task 1: The solver

**Files:**
- Create: `plugins/imu-visual/imu_solve.hpp`, `plugins/imu-visual/imu_solve.cpp`, `tests/test_imu_visual.cpp`
- Modify: `CMakeLists.txt` (source to `lio_sam`, include dir `plugins/imu-visual`, test to `lio_sam_tests`)

**Interfaces:**
- Produces:
  ```cpp
  struct ImuTrace { std::vector<double> seconds; std::vector<Eigen::Vector3d> acceleration; };  // from the first sample, m/s², IMU axes
  struct ImuStretch { std::size_t from = 0, to = 0; bool empty() const { return to <= from; } };  // samples [from, to)
  struct SolvedMounting {
    Eigen::Matrix3d rot = Eigen::Matrix3d::Identity(), rpy = Eigen::Matrix3d::Identity();
    double spreadUp = 0, spreadForward = 0;  // degrees: how far single readings stray from the mean direction
    bool canRound = false;                   // both directions within 10° of an axis
    Eigen::Matrix3d roundedRot = Eigen::Matrix3d::Identity();
    double roundingOff = 0;                  // degrees between rot and roundedRot
    std::string problem;                     // why nothing was solved, or empty
  };
  ImuTrace readImuTrace(const std::string& recording, const std::string& topic, bool inG, double gravity, double seconds = 120);
  ImuTrace traceOf(const std::vector<ImuSample>& samples, bool inG, double gravity);  // used by readImuTrace and tests
  ImuStretch findStill(const ImuTrace& t);
  ImuStretch findPullingAway(const ImuTrace& t, const ImuStretch& still);
  SolvedMounting solveMounting(const ImuTrace& t, const ImuStretch& still, const ImuStretch& away);
  ```

- [ ] **Step 1: Write the failing tests** in `tests/test_imu_visual.cpp` (suite `ImuVisual`). A helper builds a 100 Hz trace for an IMU turned by a known `Eigen::Matrix3d turn` (IMU→vehicle): 3 s still reading `turn.transpose() * (0,0,9.81)`, then 2 s reading `turn.transpose() * (1.5,0,9.81)`, plus ±0.02 noise.
  - `SolvesAnIdentityMount`: `turn = I` → `rot.isApprox(I, 1e-2)`, `rpy.isApprox(rot.transpose())`, `canRound`, `roundedRot == I` exactly.
  - `SolvesATurnedMount`: `turn` = x left, y up, z back (columns (0,1,0),(0,0,1),(-1,0,0)) → `roundedRot == turn` exactly; `rot * reading_at_rest` ≈ (0,0,9.81); `toLidarFrame` with `config.extrinsicRot = roundedRot` of a rest reading gives z ≈ 9.81.
  - `FindsTheStretches`: `findStill` lies within the first 3 s; `findPullingAway` starts at or after 3 s.
  - `ReadsGAsAcceleration`: `traceOf` with `inG = true, gravity = 9.8` of a reading (0,0,1) gives (0,0,9.8).
  - `SaysWhenItNeverMoves`: only still samples → `findPullingAway(...).empty()`, `solveMounting(...).problem` contains "no push".
  - `ReadsTheRecording`: write a bag with `writeBag` (tests/bag_writer.hpp) holding the turned trace on `/imu`; `readImuTrace(path, "/imu", false, 9.81)` has the same count and `seconds.front() == 0`; a `seconds = 1` limit reads about 100 samples.
  - `RoundsWithoutMinusZero`: every cell of `roundedRot` of the turned case is exactly 0, 1 or -1 and `!std::signbit` for zeros.
- [ ] **Step 2: Run, expect a compile failure** — `cmake -S . -B build && cmake --build build -j8 --target lio_sam_tests` → `imu_solve.hpp: No such file`.
- [ ] **Step 3: Implement** `imu_solve.cpp`. `readImuTrace` uses `readBag` with only `imuTopic`, collects into a vector, and stops by throwing a private sentinel type after `seconds`. `findStill`: 1 s windows stepped by 0.1 s over the trace, smallest variance of `|a|`. `findPullingAway`: up = mean direction in still; for 0.5 s windows after still, horizontal = mean − (mean·up)up; first with |horizontal| > 0.3 m/s². `solveMounting`: forward = normalized horizontal of (mean in away − mean in still), left = up × forward, rows of `rot` = forward, left, up; `rpy = rot.transpose()`; spreads are the RMS angle of single readings from the stretch's mean direction (forward: horizontal part of each reading minus the still mean); rounding snaps each of forward and up to the nearest signed axis when within 10° and distinct, left = up × forward, then `.array() + 0.0`.
- [ ] **Step 4: Run** `./build/lio_sam_tests --gtest_filter='ImuVisual.*'` → 7 PASS.
- [ ] **Step 5: Commit** `git commit -m "IMU visual: solve the IMU's rotation from the recording"`.

### Task 2: The picture's arrow and click

**Files:**
- Modify: `plugins/imu-vision/imu_view.hpp`, `plugins/imu-vision/imu_view.cpp`, `plugins/viewer/test_viewer.cpp`

**Interfaces:**
- Produces: `void MountingPicture::setAcceleration(const std::optional<Eigen::Vector3d>& inLidar);` (drawn from the IMU as a white arrow, length scaled so 9.81 m/s² = the IMU axis length, with the value in m/s² beside the tip); `signal void MountingPicture::clicked();` emitted on release after a press that moved under 4 px and no second press within `QApplication::doubleClickInterval()`; `signal void ImuView::pictureClicked();` forwarding it; `MountingPicture* ImuView::picture()`.

- [ ] **Step 1: Write the failing test** `carClickOpensButDragDoesNot` in the viewer tests: make an `ImuView`, `QSignalSpy` on `pictureClicked`; `QTest::mouseClick` on the picture, wait `doubleClickInterval + 100` ms → 1 signal; a press, a 40 px move, a release → still 1; a double-click → still 1 and the view is reset (`arrow(0)` equals the one before any drag).
- [ ] **Step 2: Run** `QT_QPA_PLATFORM=offscreen ./build/plugins/viewer/lio_sam_viewer_tests carClickOpensButDragDoesNot` → compile failure (no `pictureClicked`).
- [ ] **Step 3: Implement** the signal (a single-shot `QTimer` started on an unmoved release, stopped by a double-click) and `setAcceleration`. Tooltip of the picture: "Drag to look from another side; double-click to go back; click to solve the rotation from the recording".
- [ ] **Step 4: Run** the test and `imuPictureFollowsTheNumbers` → PASS.
- [ ] **Step 5: Commit** `git commit -m "IMU picture: an acceleration arrow, and a click"`.

### Task 3: The IMU visual window, wired to Settings

**Files:**
- Create: `plugins/imu-visual/imu_visual_dialog.hpp`, `plugins/imu-visual/imu_visual_dialog.cpp`, `plugins/imu-visual/README.md`
- Modify: `plugins/viewer/CMakeLists.txt` (dialog sources, include `../imu-visual`), `plugins/viewer/settings_dialog.{hpp,cpp}`, `plugins/viewer/main_window.cpp` (line ~761: `dialog.setRecording(bagPath_)`), `plugins/viewer/test_viewer.cpp`, `docs/guide/sensors.md`

**Interfaces:**
- Consumes: Task 1's API; Task 2's `setAcceleration`, `pictureClicked`.
- Produces:
  ```cpp
  class ImuVisualDialog : public QDialog {  // objectName "imuVisual"
   public:
    ImuVisualDialog(const ImuTrace& trace, QWidget* parent = nullptr);
    SolvedMounting solved() const;
    Eigen::Matrix3d chosenRot() const;  // rounded if "Round to right angles" is checked
   signals:
    void chosen(const Eigen::Matrix3d& rot, const Eigen::Matrix3d& rpy);
  };
  void SettingsDialog::setRecording(const QString& path);
  ```
  Children by objectName: `imuPlot` (the plot widget), `imuTime` (QSlider), `imuPlay`, `markStill`, `markPull` (QRadioButton), `imuRound` (QCheckBox), `imuWords` (QLabel), `imuMatrices` (QLabel), `imuCopy`, `imuUse` (QPushButton).

- [ ] **Step 1: Write the failing viewer test** `solvesTheImuFromTheRecording`: write a bag (helper from Task 1's shape, IMU turned x left, y up, z back) with `writeBag`; `SettingsDialog d(Config{}, Config{}); d.setRecording(path); d.openPage("IMU");` set `imuTopic` to `/imu`; with a `QTimer::singleShot(0)` find `imuVisual`, check `imuWords` contains "x left", `imuRound` checked, click `imuUse`; emit the picture click via `findChild<ImuView*>("imuView")->picture()` → then `extrinsicRot` text equals "0, 0, -1, 1, 0, 0, 0, 1, 0" and `extrinsicRPY` is its transpose. Also: with no recording, the click shows a message box whose text contains "Import a recording"; with a still-only bag, `imuUse` is disabled and `imuWords` contains "no push".
- [ ] **Step 2: Run** → compile failure (no `setRecording`).
- [ ] **Step 3: Implement** the dialog (layout: picture left; plot, slider with play, the mark radios, words, matrices right; buttons bottom; dragging on the plot sets the marked stretch and re-solves; the slider sets `setAcceleration(chosenRot() * a)` and the picture's mounting to the chosen rotation; one line under the words: "This is the IMU against the vehicle: it is the IMU against the lidar if the lidar's x faces forward and z up."). In `SettingsDialog`, on `pictureClicked`: without a recording, a message "Import a recording first: IMU visual solves the rotation from its IMU."; otherwise read with a wait cursor using the page's topic, g checkbox and gravity (read errors in a message), then `open()` the dialog; `chosen` writes both rows with the existing `put`. Copy puts `extrinsicRot: [..]` and `extrinsicRPY: [..]` lines on the clipboard.
- [ ] **Step 4: Run** the new test, `settingsMenuOpensEachPage`, `imuPictureFollowsTheNumbers` → PASS.
- [ ] **Step 5: Docs.** `plugins/imu-visual/README.md` (what it does, the rules from the spec, files, tests); `docs/guide/sensors.md` under "See it in the viewer": a click on the car opens IMU visual, what the stretches are, pulling away is forward, lidar must face forward.
- [ ] **Step 6: Checks** — clang-format, US spelling, links, full suite `env -u DISPLAY -u WAYLAND_DISPLAY ctest --test-dir build -j8 -E campus` → all pass.
- [ ] **Step 7: Commit** `git commit -m "IMU visual: click the car to solve the IMU's rotation from the recording"`.
