#pragma once
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "lio_sam_offline/landmarks.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "verify.hpp"

namespace lio_sam_offline {

// Measures surveyed points in LAS or LAZ files of any maker, so that certifying-map can judge them.

// What the submitter states.
struct CloudOptions {
  std::set<std::string> corners;      // names of the points that are building corners or poles: only they test x and y
  bool allCorners = false;            // every point is one
  double heightUnit = 0;              // metres in one unit of height, for files that do not state it; 0: not stated
  std::vector<Eigen::Vector2d> area;  // as in Criteria: what fails outside it does not stop a pass
};

// Why a submittal cannot pass, though nothing measured misses the target.
struct Block {
  Deficiency why;
  bool flat = false, up = false;  // no class is stated for x and y, for the height
};

struct CloudMeasure {
  // For verify(): `las` set, `origin` set, and one landmark for each of `points`, seen where it was measured. Its
  // `vertical` says whether the ground was found there, `horizontal` whether its corner or pole was; unseen if neither was.
  // Control points are marked as used.
  Map map;
  std::vector<Landmark> points;    // the surveyed points to judge: check points close together count once
  std::vector<std::string> notes;  // about the files and points, to report
  std::vector<Block> blocks;
  std::vector<std::pair<std::string, std::string>> why;  // point name, why it was not measured as expected
  double extentX = 0, extentY = 0;                       // metres that the bulk of the cloud covers
  std::vector<Eigen::Vector2d> spread;                   // x and y of points taken evenly from all the files
  std::vector<Eigen::Vector2d> within;                   // and of points around the approved area, if there is one
};

// `surveyed`: full coordinates in metres, heights as `options.heightUnit` says. All files are searched together, at full
// density. Throws std::runtime_error naming a file that cannot be read.
CloudMeasure measureCloud(const std::vector<std::string>& files, const std::vector<Landmark>& surveyed,
                          const CloudOptions& options = {});

// The rules that hold for a point cloud only, applied to what verify() made of `measured`.
void judgeCloud(const CloudMeasure& measured, const Criteria& criteria, Verification& result);

}  // namespace lio_sam_offline
