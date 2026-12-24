#include <algorithm>

#include "coordinates.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

// Uncorrected, the path strays by roughly 2 cm times the square root of the metres travelled (see
// adjustment.cpp), plus heading, so beyond this a gap can hide more than about a decimetre.
constexpr double kLongGap = 100;  // metres between control points; half as much to either end
constexpr std::size_t kMostGaps = 3;

}  // namespace

std::vector<Advice> coverageAdvice(const Map& map) {
  std::vector<std::pair<std::size_t, std::string>> control;  // keyframe and name
  std::size_t placed = 0, heights = 0, checks = 0;
  for (const auto& l : map.landmarks) {
    if (!l.surveyed || l.seen.empty()) continue;
    checks += l.check;
    if (l.check) continue;
    ++placed;
    heights += l.hasHeight;
    for (const auto& s : l.seen) control.emplace_back(s.keyframe, l.name);
  }
  std::vector<Advice> out;
  if (placed == 0 || map.trajectory.size() < 2) return out;
  if (placed == 2) out.push_back({"With only two control points, a mistyped coordinate cannot be noticed. Add a third.", {}});
  if (heights == 0) out.push_back({"No control point has a height, so Adjust corrects only horizontal drift.", {}});

  if (placed >= 6 && checks == 0)
    out.push_back({"All " + std::to_string(placed) +
                       " points are used in Adjust, so their errors do not show how accurate the map is. "
                       "Set one or more to check only.",
                   {}});

  std::vector<double> travelled{0};
  for (std::size_t k = 1; k < map.trajectory.size(); ++k)
    travelled.push_back(travelled.back() + (map.trajectory[k].position - map.trajectory[k - 1].position).norm());
  std::sort(control.begin(), control.end());
  struct Gap {
    double length, excess;
    std::string where;
    std::size_t look;
  };
  std::vector<Gap> gaps;
  const auto add = [&](std::size_t from, std::size_t to, double limit, const std::string& where, double aim) {
    const double length = travelled[to] - travelled[from];
    if (length <= limit) return;
    const auto it = std::lower_bound(travelled.begin(), travelled.end(), travelled[from] + aim * length);
    gaps.push_back({length, length / limit, where, std::size_t(it - travelled.begin())});
  };
  add(0, control.front().first, kLongGap / 2, "before " + control.front().second, 0);
  for (std::size_t i = 1; i < control.size(); ++i)
    add(control[i - 1].first, control[i].first, kLongGap, "between " + control[i - 1].second + " and " + control[i].second, 0.5);
  add(control.back().first, travelled.size() - 1, kLongGap / 2, "after " + control.back().second, 1);
  std::stable_sort(gaps.begin(), gaps.end(), [](const Gap& a, const Gap& b) { return a.excess > b.excess; });
  if (gaps.size() > kMostGaps) gaps.resize(kMostGaps);
  const LengthUnit unit = unitOf(map.units, map.epsg);
  for (const auto& g : gaps)
    out.push_back({"No control for " + format("%.0f", g.length / unit.metres) + " " + unit.label + " of path " + g.where +
                       ". Add a point there.",
                   std::min(g.look, travelled.size() - 1)});
  return out;
}

}  // namespace lio_sam_offline
