#pragma once
#include <functional>
#include <string>
#include <vector>

#include "verify.hpp"

namespace lio_sam_offline {

// A file of this name marks a folder of results, so that it is not read as a submittal.
inline constexpr char kOutputMark[] = ".certifying-map-output";

struct Item {
  std::string name;
  std::string found;  // relative to the submittal; empty: missing
};

struct Result {
  std::string name, error;  // `error`: why it could not be checked
  std::string project, surveyor;
  std::string map;         // which map folder was checked, relative to the submittal
  bool fromCloud = false;  // LAS or LAZ files were checked, as there is no map folder
  Criteria criteria;
  LengthUnit unit = LengthUnit{1, "m", "meters"};  // of the map checked, and so of what was measured
  std::vector<Eigen::Vector2d> site;               // if only an approved area was judged: places the site covers
  std::string areaSize;                            // and how large the area is
  double areaScanned = 0;                          // and how much of it the scan reaches, 0 to 1
  std::vector<Item> items;
  Verification verification;
  std::vector<std::string> made, problems;  // files written; what could not be
  bool failed() const { return !error.empty(); }
};

struct Summary {
  std::vector<Result> results;
};

// The folders to check: `folder` itself, if it is one submittal, else each folder in it. A submittal by itself holds a map
// folder or is one, and a control file, settings or deliverables beside it.
std::vector<std::string> submittalsIn(const std::string& folder);

// What a submittal holds of what is asked for. `mapFolder` may be empty.
std::vector<Item> completeness(const std::string& folder, const std::string& mapFolder);

// Checks each submittal of `in` and writes its report and files into a folder of its name in `out`, and summary.html and
// summary.csv. Nothing in `in` is changed. Throws std::runtime_error if `out` holds files or cannot be written.
Summary runCertifyingMap(const std::string& in, const std::string& out,
                         const std::function<void(const std::string&)>& progress = {});

}  // namespace lio_sam_offline
