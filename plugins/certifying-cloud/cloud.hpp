#pragma once
#include <string>
#include <vector>

#include "lio_sam_offline/landmarks.hpp"
#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// Measures surveyed points in LAS or LAZ files of any maker, so that certifying-map can judge them.
struct CloudMeasure {
  // For verify(): `las` set, `origin` set, and one landmark for each surveyed point, seen where it was measured. Its
  // `vertical` says whether the ground was found there, `horizontal` whether a corner or pole was; unseen if neither was.
  // Control points are marked as used.
  Map map;
  std::vector<std::string> notes;  // about the files, to report
};

// `surveyed`: full coordinates in metres. All files are searched together, at full density.
// Throws std::runtime_error naming a file that cannot be read.
CloudMeasure measureCloud(const std::vector<std::string>& files, const std::vector<Landmark>& surveyed);

}  // namespace lio_sam_offline
