# ROS topics Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Write `ROSTOPICS.md`, what a data file holds and where it disagrees with the settings, from the command line,
`process` and the viewer's save.

**Architecture:** `plugins/ros-topics/ros_topics.{hpp,cpp}` in the core library `lio_sam`. It reads recordings through
`recordingFiles()` and `openBagFile()`, and headers of LAS, PLY, PCD and pcap directly. `apps/main.cpp` and the viewer call
`writeRosTopics()`.

**Tech Stack:** C++17, GoogleTest, Qt Test for the viewer.

**Spec:** docs/superpowers/specs/2027-01-02-ros-topics-design.md

## Global Constraints

- US English everywhere; `python3 .claude/skills/american-english/us_english.py` reports 0.
- clang-format on every changed C++ file; -Wall -Wextra -Werror.
- Writing `ROSTOPICS.md` never makes `process` or a save fail.
- The file is named `ROSTOPICS.md` exactly.

## Review Focus

- A recording whose lidar topic cannot be decoded (raw packets only): the report still lists the topics.
- A folder or split recording: the rate uses the whole span of all its files.
- A LAS 1.4 file: the point count comes from the 64-bit field when the legacy one is 0.
- A pcap with a Linux "cooked" link type or a big-endian header: read or named plainly, never a crash.
- An empty or truncated file of any kind: a plain error, not a crash.

---

### Task 1: The report of a recording

**Files:** Create `plugins/ros-topics/ros_topics.hpp`, `plugins/ros-topics/ros_topics.cpp`, `tests/test_ros_topics.cpp`.
Modify `CMakeLists.txt` (source in `lio_sam`, include path, test file, test file in the LIO_SAM_PROGRAM list).

**Interfaces:**
- Produces: `std::string describeDataFile(const std::string& path, const Config* settings = nullptr);` (Markdown; throws
  std::runtime_error if the file cannot be read) and
  `std::string writeRosTopics(const std::string& path, const Config* settings, const std::string& folder);` (returns the
  path written; throws if it cannot be written).

- [ ] Tests `RosTopics.ListsEveryTopicWithItsRate`, `RosTopics.DescribesTheFirstScanAndImu`,
  `RosTopics.NamesEachConflictWithWhatToSet` (missing IMU topic with the alternatives; IMU under 100 Hz; Horizon_SCAN
  unlike the scan; N_SCAN unlike the rings), `RosTopics.SaysWhenThereIsNoConflict`, `RosTopics.WritesTheFileInTheFolder`.
  Watch them fail.
- [ ] Implement; watch them pass; commit.

### Task 2: Headers of files without topics

**Files:** Modify `plugins/ros-topics/ros_topics.cpp`, `tests/test_ros_topics.cpp`.

- [ ] Tests `RosTopics.DescribesALasHeader` (via `exportLas`), `RosTopics.DescribesAPlyAndAPcdHeader` (via `exportMap`),
  `RosTopics.DescribesAPcap` (written in the test: Ethernet, IPv4, UDP to 7502 and 7503 → Ouster),
  `RosTopics.RefusesWhatItCannotRead` (empty file, unknown ending). Watch them fail.
- [ ] Implement; watch them pass; commit.

### Task 3: Where it is written

**Files:** Modify `apps/main.cpp` (command `topics`, usage, `process` writes it), `plugins/viewer/main_window.cpp`
(`saveMapTo` and `save` write it when `bagPath_` is set), `plugins/viewer/test_viewer.cpp`, `tests/test_ros_topics.cpp`.

- [ ] Tests `RosTopicsCommandLine.WritesTheReport` (topics with and without `--sensor`; a bad file fails with a message)
  and viewer `savingWritesRosTopics`. Watch them fail.
- [ ] Implement; watch them pass; commit.

### Task 4: Documents

**Files:** Create `plugins/ros-topics/README.md`. Modify `docs/guide/command-line.md`, `docs/guide/troubleshooting.md`,
`README.md` plugin list if it has one.

- [ ] Write; run spelling, links and the full suite; commit.

## Closing checks

- `env -u DISPLAY -u WAYLAND_DISPLAY ctest --test-dir build -j8 -E campus` → all pass.
- clang-format, US spelling and links clean.
- Run `topics` on `2022-03-08-12-42-07.bag` with the filtered model: the report names the 20 Hz IMU as a conflict.
