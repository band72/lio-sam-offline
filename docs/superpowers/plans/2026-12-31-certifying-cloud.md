# Certifying cloud Implementation Plan

**Goal:** certifying-map checks a submittal that holds a LAS or LAZ and a control CSV.
**Spec:** docs/superpowers/specs/2026-12-31-certifying-cloud-design.md
**Architecture:** `las_read` streams points; `plugins/certifying-cloud` turns a submittal's clouds and surveyed points into a `Map`
with one sighting per measured point; `verify()` judges it.

## Global Constraints
New feature code in `plugins/certifying-cloud/`; submitted files never written; C++17, Linux; clang-format 18; all tests pass.

## Review Focus
- A cloud in feet, or with heights in another unit than positions: errors are right.
- A surveyed point beside a wall, under a roof or tree, or at the edge of the data: ground is measured or nothing, never the roof.
- A map that is wrong by meters in height is reported as a miss, not as "not found".
- A submittal folder with tiles or imagery in subfolders is one submittal.
- Tens of millions of points and hundreds of surveyed points: finishes, in bounded memory.

### Task 1: Stream the points of a LAS or LAZ
- `src/include/lio_sam_offline/las_read.hpp`: `struct LasFrame{double horizontal, vertical; std::string system, note;};`
  `LasFrame lasFrame(path)`; `void forEachLasPoint(path, const std::function<void(const Eigen::Vector3d&, std::uint8_t cls)>&)`
  (meters, full coordinates, noise and withheld skipped). `openLas` uses the same reader.
- Test (`tests/test_las_read.cpp`): every kept point in meters for a feet file; noise skipped. RED, GREEN, commit.

### Task 2: The plugin, and certifying-map using it
- `plugins/certifying-cloud/{cloud.hpp,cloud.cpp,README.md}`:
  `struct CloudMeasure{Map map; std::vector<std::string> notes;};`
  `CloudMeasure measureCloud(const std::vector<std::string>& files, const std::vector<Landmark>& surveyed)`.
- `verify`: `PointResult::hasFlat`; notes for a `map.las` map; control wins over check.
- `submittal`: falls back to the clouds; one submittal rule; `Result::fromCloud`. `board_report`: statement, "height only".
- Tests (`tests/test_certifying_cloud.cpp`): known vertical offset gives that RMSE and "height only"; corners and poles give
  horizontal errors; point outside the cloud leaves not verified; meters-high map misses; roof over a point is not measured as
  ground; unclassified cloud; feet; subfolders; control listed as check.

### Task 3: Docs, and proof against a map's own figures
- `docs/guide/certifying-map.md`, `submittals.md` mention; README; TODO.
- Run the example submittal's `cloud.las` without its map and compare with the map's figures (34 points, H 0.6, V 2.6 cm); time the
  USGS tile (read only). Fix what is off. Commit.
