#include "control_lines.hpp"

#include <algorithm>
#include <optional>
#include <stdexcept>

#include "../../src/text_file.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/units.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Vector3d;

// The oldest version of DXF, as for the path alone: every CAD program reads it, and it needs no list of layers.
class Drawing {
 public:
  Drawing(std::ostream& out, double unit) : out_(out), unit_(unit) {
    // Points as a cross in a circle, 0.2 m wide: by default they are single dots.
    out_ << "0\nSECTION\n2\nHEADER\n9\n$PDMODE\n70\n34\n9\n$PDSIZE\n40\n" << format("%.4f", 0.2 / unit_);
    out_ << "\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n";
  }
  void line(const char* layer, int color, const Vector3d& from, const Vector3d& to) {
    begin("LINE", layer, color), at(10, from), at(11, to);
  }
  void point(const char* layer, int color, const Vector3d& p) { begin("POINT", layer, color), at(10, p); }
  void text(const char* layer, int color, const Vector3d& p, const std::string& words) {
    begin("TEXT", layer, color), at(10, p);
    out_ << "40\n" << format("%.4f", 0.25 / unit_) << "\n1\n" << words << "\n";
  }
  void path(const char* layer, int color, const std::vector<TrajectoryPoint>& points, const Vector3d& origin) {
    begin("POLYLINE", layer, color);
    out_ << "66\n1\n70\n8\n10\n0.0\n20\n0.0\n30\n0.0\n";
    for (const auto& p : points) begin("VERTEX", layer, color), out_ << "70\n32\n", at(10, p.position + origin);
    begin("SEQEND", layer, color);
  }
  void end() { out_ << "0\nENDSEC\n0\nEOF\n"; }

 private:
  void begin(const char* kind, const char* layer, int color) {
    out_ << "0\n" << kind << "\n8\n" << layer << "\n62\n" << color << "\n";
  }
  void at(int code, const Vector3d& p) {
    for (int i = 0; i < 3; ++i) out_ << code + 10 * i << "\n" << format("%.4f", p[i] / unit_) << "\n";
  }
  std::ostream& out_;
  double unit_;
};

enum Color { kRed = 1, kYellow = 2, kGreen = 3, kCyan = 4, kBlue = 5, kMagenta = 6, kWhite = 7, kGray = 8 };

// The map where Adjust would put it before bending it. Nothing if Adjust cannot work with these landmarks.
std::optional<Map> inPlace(Map map) {
  map.cloud.reset(new MapCloud);  // only the path matters
  map.sizes.assign(map.trajectory.size(), {0, 0});
  try {
    Map out = adjust(map).map;
    if (!out.origin) return std::nullopt;
    out.trajectory = std::move(out.unadjusted);
    out.unadjusted.clear();
    return out;
  } catch (const std::runtime_error&) {
    return std::nullopt;
  }
}

}  // namespace

std::vector<ControlTie> controlTies(const Map& map) {
  const auto placement = surveyPlacement(map);
  std::vector<ControlTie> out;
  for (const auto& l : map.landmarks)
    for (const auto& s : l.seen) {
      const TieRole role = correctsHorizontal(l) || correctsHeight(l) ? TieRole::Control
                           : l.check || l.surveyed                    ? TieRole::Check
                                                                      : TieRole::None;
      ControlTie t{l.name, s.keyframe, s.local, {}, l.check, role};
      if (placement && l.surveyed) {
        t.control = placement->inverse() * *l.surveyed;
        if (!l.hasHeight) t.control->z() = positionOf(map, s).z();
      }
      out.push_back(std::move(t));
    }
  return out;
}

ControlLines writeControlLines(const Map& original, const std::string& path) {
  const std::optional<Map> placed = original.origin ? std::nullopt : inPlace(original);
  const Map& map = placed ? *placed : original;
  if (map.loops.empty() &&
      std::none_of(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return !l.seen.empty(); }))
    throw std::runtime_error(
        "no control point has been placed in the map yet, and it has no loops, so there are no lines to export");
  for (const auto& l : map.landmarks) checkLandmarkName(l.name);
  const LengthUnit unit = unitOf(map.units, map.epsg);
  const Vector3d origin = map.origin.value_or(Vector3d::Zero());
  const bool bent = !map.trajectory.empty() && map.unadjusted.size() == map.trajectory.size();
  ControlLines count;
  count.preview = placed.has_value();
  writeFile(path, [&](std::ostream& out) {
    Drawing d(out, unit.meters);
    const Vector3d beside(0.2, 0.2, 0);  // of texts
    if (bent) d.path("TRAJECTORY_BEFORE", kGray, map.unadjusted, origin);
    d.path("TRAJECTORY", kWhite, map.trajectory, origin);
    for (const auto& l : map.loops) {
      d.line("LOOP_CLOSURES", kBlue, map.trajectory.at(l.now).position + origin, map.trajectory.at(l.before).position + origin);
      ++count.loops;
    }
    for (const auto& l : map.landmarks) {
      const bool surveyed = l.surveyed && map.origin;  // otherwise the two are not in the same coordinates
      Vector3d mean = Vector3d::Zero();
      for (const auto& s : l.seen) mean += (positionOf(map, s) + origin) / double(l.seen.size());
      if (surveyed && (l.hasHeight || !l.seen.empty())) {
        const char* layer = l.check ? "CHECK" : "CONTROL";
        const Vector3d p(l.surveyed->x(), l.surveyed->y(), l.hasHeight ? l.surveyed->z() : mean.z());
        d.point(layer, l.check ? kCyan : kGreen, p);
        d.text(layer, l.check ? kCyan : kGreen, p + beside, l.name);
      } else if (!l.seen.empty()) {
        d.point("LANDMARKS", kMagenta, mean);
        d.text("LANDMARKS", kMagenta, mean + beside, l.name);
      }
      const auto lines = [&](const std::vector<TrajectoryPoint>& where, const Sighting& s, const char* lead, int leadColor,
                             const char* difference, int differenceColor) {
        const auto& scanner = where.at(s.keyframe);
        const Vector3d shown = scanner.transform() * s.local + origin;
        d.line(lead, leadColor, scanner.position + origin, shown);
        if (!surveyed) return;
        const Vector3d to(l.surveyed->x(), l.surveyed->y(), l.hasHeight ? l.surveyed->z() : shown.z());
        d.line(difference, differenceColor, shown, to);
        const Vector3d off = (to - shown) / unit.meters;
        d.text(difference, differenceColor, shown - beside,
               format("dx %+.3f dy %+.3f", off.x(), off.y()) + (l.hasHeight ? format(" dz %+.3f", off.z()) : ""));
      };
      for (const auto& s : l.seen) {
        if (bent) lines(map.unadjusted, s, "LEAD_LINES_BEFORE", kGray, "DIFFERENCES_BEFORE", kMagenta);
        lines(map.trajectory, s, "LEAD_LINES", kYellow, "DIFFERENCES", kRed);
        ++count.leads, count.differences += surveyed;
      }
    }
    d.end();
  });
  return count;
}

}  // namespace lio_sam_offline
