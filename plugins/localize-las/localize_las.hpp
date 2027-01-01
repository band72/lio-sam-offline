#pragma once
// Localize a LAS or LAZ file: turns its points about the vertical, shifts them and, only if asked, scales them horizontally,
// and writes them to a new LAS file. Every point and everything recorded with it is kept. No Qt or VTK.
#include <cstdint>
#include <string>
#include <vector>

#include "las_read.hpp"
#include "localize.hpp"

namespace lio_sam_offline {

struct LasLocalizeOptions {
  bool scale = false;
  int epsg = 0;  // the system of the targets, written into the new file; 0: none named
};

struct LasLocalized {
  std::uint64_t points = 0;
  std::string report;  // as also written beside the file
};

// The unit that the file's x and y are in, for what is shown.
LengthUnit lasUnit(const LasFrame& frame);
// A CSV of points in the units of a file with `frame`, in meters.
std::vector<Landmark> readLasPoints(const std::string& path, const LasFrame& frame);
// `targets` matched by name to `now`, where the points are in the file. `notes` says which have no place in `from`.
std::vector<LocalizePoint> lasPoints(const std::vector<Landmark>& now, const std::vector<Landmark>& targets,
                                     const std::string& from, std::vector<std::string>& notes);

// `source` and `target`: CSV files of name,x,y,z[,use] in the units of `in`: where points are in it, and where they must be.
// Writes `out`, a .las file, and a report beside it with the extension .txt. Throws std::runtime_error.
LasLocalized localizeLas(const std::string& in, const std::string& source, const std::string& target, const std::string& out,
                         const LasLocalizeOptions& options = {});

}  // namespace lio_sam_offline
