# Run config Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A Config tab and `RUN-Config.md` that list a run's settings by sensor.

**Architecture:** `plugins/report-config/report_config.{hpp,cpp}` in the core library turns a `Config` (or a map's SLAM log
settings line) into Markdown and writes it. The viewer's `plugins/report-config/config_tab.cpp` shows it; `process` and the
viewer's saves write it.

**Tech Stack:** C++17, Eigen, yaml-cpp (through `parseConfig`), Qt 5, GoogleTest.

**Spec:** docs/superpowers/specs/2027-01-02-run-config-design.md

## Global Constraints
- C++17 only. US English. New code under `plugins/report-config/`.
- File name exactly `RUN-Config.md`. Tab title exactly `Config`, between `Topics` and `Logs`.

## Review Focus
- A map without a SLAM log (older maps): no file, the tab shows the current settings and says why.
- A settings line that cannot be read (damaged log): the tab says so; saving still works.
- Topic names with spaces or colons survive the line round trip.
- Writing fails (read-only folder): the map is saved, no `.part` left behind.
- Values equal to the defaults are not marked changed, even after float rounding in the line.

---

### Task 1: The report and the file (core)

**Files:** Create `plugins/report-config/report_config.{hpp,cpp}`, `tests/test_report_config.cpp`; modify `CMakeLists.txt`.

**Interfaces — Produces:**
```
Config configFromSettingsLine(const std::string& line);              // throws std::runtime_error
std::string runConfigText(const Config& c, const SlamLog* run = nullptr);
std::string runConfigOfMap(const Map& map);                           // "" if the map has no settings line
void writeRunConfig(const Map& map, const std::string& folder);       // nothing if "", .part then rename
```

- [ ] Tests: round trip of `settingsLine(c)` through `configFromSettingsLine` (topics with spaces and colons, matrices,
      selfBox); sections present; GPS off says "Not used"; a changed value is marked and a default is not; angles in
      degrees for LIO-SAM's example rotations; `writeRunConfig` writes `RUN-Config.md`, writes nothing for a map
      without a log, and leaves no `.part`; `process` writes `RUN-Config.md`.
- [ ] Watch them fail, implement, watch them pass. Call `writeRunConfig` in `process` after `saveMap`, with a note on
      failure like ROSTOPICS.md.

### Task 2: The Config tab and the viewer's saves

**Files:** Create `plugins/report-config/config_tab.cpp`; modify `plugins/viewer/main_window.{hpp,cpp}`,
`plugins/viewer/CMakeLists.txt`, the viewer tests.

- [ ] Tests: `rightPanelHasLandmarksTopicsAndLogs` expects Landmarks, Topics, Config, Logs; the Config tab shows the
      current settings with no map and the run's after a map with a log is loaded; saving writes `RUN-Config.md`.
- [ ] Implement `MainWindow::updateConfig()` (called with `updateTopics()`), and `writeRunConfig` in `saveMapTo` and `save`.

### Task 3: Docs
- [ ] `plugins/report-config/README.md`, the viewer guide's tabs, `docs/guide/command-line.md` (what `process` writes),
      README "New since", TODO. Spelling, links, clang-format, the full suite.
