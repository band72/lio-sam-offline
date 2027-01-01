#pragma once
#include <string>
#include <vector>

#include "verify.hpp"

namespace lio_sam_offline {

// Partial certification: only an outlined part of a site is judged.

inline constexpr char kAreaFile[] = "approved-area.csv";

// Corners in order, full coordinates in meters.
using Outline = std::vector<Eigen::Vector2d>;

// The file is a heading x,y and then a corner on each line, in units of `meters`. Throws std::runtime_error saying why it
// cannot be used: it cannot be read, has fewer than 3 corners or no size, or its sides cross.
Outline readOutline(const std::string& path, double meters);
std::string outlineCsv(const Outline& outline, double meters);
// Why these corners make no outline; empty if they do.
std::string outlineFault(const Outline& outline);

bool insideOutline(const Outline& outline, const Eigen::Vector2d& place);  // on a side counts as inside
double sizeOf(const Outline& outline);                                     // square meters

// The rules for a part of a site, applied to what verify() made of the check points.
void judgeArea(Verification& result, const Criteria& criteria);
// How much of the outline the scan reaches, 0 to 1. `points`: of the scan, all over the outline's surroundings.
double scannedShare(const std::vector<Eigen::Vector2d>& points, const Outline& outline);
// A pass needs the scan to reach two thirds of the outline; `share` as scannedShare().
void judgeScanned(Verification& result, double share);
// The check points left out, and the largest error among them in meters.
struct LeftOut {
  std::size_t points = 0;
  double worst = 0;
};
LeftOut leftOut(const std::vector<PointResult>& points);

// The places the site covers: the middle of each square that any of `points` is in. The squares are at least 1 m.
std::vector<Eigen::Vector2d> siteOf(const std::vector<Eigen::Vector2d>& points);
double shareInside(const std::vector<Eigen::Vector2d>& site, const Outline& outline);  // 0 to 1

// A drawing for a report, north up: the site gray, the outline dotted, the check points filled inside and hollow outside.
std::string planSvg(const std::vector<Eigen::Vector2d>& site, const Outline& outline, const std::vector<PointResult>& points);

}  // namespace lio_sam_offline
