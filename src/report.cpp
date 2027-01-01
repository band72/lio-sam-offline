#include "lio_sam_offline/report.hpp"

#include <algorithm>
#include <cmath>

#include "coordinates.hpp"
#include "html.hpp"
#include "lio_sam_offline/audit.hpp"
#include "point_errors.hpp"
#include "shift.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

std::string number(double v, int digits = 3) { return format("%.*f", digits, v); }

std::string difference(double v) {
  const std::string text = format("%+.3f", v);
  return text == "-0.000" || text == "+0.000" ? "0.000" : text;
}

using Rows = std::vector<std::vector<std::string>>;

// The first column is text and the others numbers. Cells are HTML.
std::string table(const std::vector<std::string>& head, const Rows& rows) {
  std::string out = "<table><thead><tr>";
  for (const auto& h : head) out += "<th>" + h + "</th>";
  out += "</tr></thead><tbody>\n";
  for (const auto& row : rows) {
    out += "<tr>";
    for (const auto& c : row) out += "<td>" + c + "</td>";
    out += "</tr>\n";
  }
  return out + "</tbody></table>\n";
}
std::int64_t nanoseconds(const TrajectoryPoint& p) { return p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9); }

std::string timeText(const TrajectoryPoint& p) {
  const std::int64_t ns = nanoseconds(p);
  std::string out = format("%lld.%09lld s", static_cast<long long>(ns / 1000000000), static_cast<long long>(ns % 1000000000));
  const std::time_t seconds = ns / 1000000000;
  if (seconds > 946684800) {  // from 2000 on; earlier means the clock was never set
    std::tm t{};
    platform::utcTime(&seconds, &t);
    char text[40];
    std::strftime(text, sizeof text, "%Y-%m-%d %H:%M:%S UTC", &t);
    out = std::string(text) + " (" + out + ")";
  }
  return (p.timeNs != 0 ? "" : "≈ ") + out;
}

bool isSurveyed(const Landmark& l, bool check) { return l.surveyed && !l.seen.empty() && l.check == check; }

// Only for control points that do not correct everything that was surveyed.
bool isPartial(const Landmark& l) { return l.surveyed && !l.check && (!l.horizontal || (l.hasHeight && !l.vertical)); }

std::string pointTable(const Map& map, bool check) {
  Rows rows;
  std::vector<std::string> head{"Point", "Easting", "Northing", "Height", "ΔE", "ΔN", "ΔH", "Horizontal", "Seen"};
  const bool partial = std::any_of(map.landmarks.begin(), map.landmarks.end(),
                                   [&](const Landmark& l) { return isSurveyed(l, check) && isPartial(l); });
  if (partial) head.push_back("Corrects");
  for (const auto& l : map.landmarks) {
    if (!isSurveyed(l, check)) continue;
    const Vector3d off = *surveyOffset(map, l), &at = *l.surveyed;
    rows.push_back({safe(l.name), number(at.x()), number(at.y()), l.hasHeight ? number(at.z()) : "–", difference(off.x()),
                    difference(off.y()), l.hasHeight ? difference(off.z()) : "–", number(off.head<2>().norm()),
                    std::to_string(l.seen.size())});
    if (partial)
      rows.back().push_back(!l.horizontal ? "Height" : l.hasHeight && l.vertical ? "Horizontal and height" : "Horizontal");
  }
  return table(head, rows) +
         (partial ? "<p class=note>What a point does not correct was left out of Adjust and is not counted in the totals of "
                    "this report.</p>\n"
                  : "");
}

std::string accuracyTable(const Accuracy& control, const Accuracy& check, bool allUsed, bool independent,
                          const LengthUnit& unit) {
  Rows rows;
  const auto add = [&](const char* name, const Accuracy& a) {
    if (a.points == 0) return;
    const bool flat = a.horizontals > 0;
    rows.push_back({name, std::to_string(a.points), flat ? number(a.x) : "–", flat ? number(a.y) : "–",
                    flat ? number(a.horizontal) : "–", a.heights ? number(a.height) : "–"});
  };
  add(allUsed ? "Control points (used in Adjust)" : "Control points", control);
  add(independent ? "Check points (independent)" : "Check points", check);
  if (rows.empty()) return "";
  return table({std::string("RMSE in ") + unit.name, "Points", "Easting", "Northing", "Horizontal", "Height"}, rows);
}

// The same map with `meters` meters to each of its numbers.
Map inUnits(const Map& map, double meters) {
  Map out = map;
  if (meters == 1) return out;
  if (out.origin) *out.origin /= meters;
  for (auto* path : {&out.trajectory, &out.unadjusted})
    for (auto& p : *path) p.position /= meters;
  for (auto& l : out.landmarks) {
    if (l.surveyed) *l.surveyed /= meters;
    for (auto& s : l.seen) s.local /= meters;
  }
  for (auto* points : {&out.history.placedBy, &out.history.leveledBy, &out.history.landmarks, &out.history.lastAdjust,
                       &out.history.editedAt, &out.history.localizedFrom})
    for (auto& p : *points)
      if (p.surveyed) *p.surveyed /= meters;
  out.misclosure.error /= meters, out.misclosure.corrected /= meters, out.misclosure.length /= meters;
  return out;
}

// How far apart the places are where the map shows one landmark.
double spreadOf(const Map& map, const Landmark& l) {
  double apart = 0;
  for (const auto& p : l.seen)
    for (const auto& q : l.seen) apart = std::max(apart, (positionOf(map, p) - positionOf(map, q)).norm());
  return apart;
}

// Every landmark that Adjust used, with its error when the map was only turned and shifted into place, and now.
std::string usedTable(const Map& map, const LengthUnit& unit) {
  Map before = map;
  if (map.unadjusted.size() == map.trajectory.size()) before.trajectory = map.unadjusted;
  Rows rows;
  for (const auto& l : map.landmarks) {
    if (!l.used || l.seen.empty()) continue;
    const auto was = surveyOffset(before, l), is = surveyOffset(map, l);
    const std::string seen = std::to_string(l.seen.size());
    const bool known = !map.unadjusted.empty();
    if (was && is)
      rows.push_back({safe(l.name),
                      !l.hasHeight    ? "Control point, no height"
                      : !l.horizontal ? "Control point, height only"
                      : !l.vertical   ? "Control point, horizontal only"
                                      : "Control point",
                      seen, known ? number(was->head<2>().norm()) : "–", known && l.hasHeight ? number(std::abs(was->z())) : "–",
                      number(is->head<2>().norm()), l.hasHeight ? number(std::abs(is->z())) : "–"});
    else
      rows.push_back({safe(l.name), "Seen " + seen + " times, not surveyed", seen, known ? number(spreadOf(before, l)) : "–", "–",
                      number(spreadOf(map, l)), "–"});
  }
  if (rows.empty()) return "";
  return table({"Point", "Used as", "Seen", "Before, horizontal", "Before, height", "After, horizontal", "After, height"}, rows) +
         "<p class=note>Errors in " + unit.name +
         ". Before: with the map only turned and shifted into place. After: once Adjust had corrected the path. For a landmark "
         "without surveyed coordinates: how far apart the places are where the map shows it.</p>\n";
}

// What the last step left at the control points that it moved the whole map onto.
std::string wholeMoveTable(const Map& map, const LengthUnit& unit) {
  Rows rows;
  for (const auto& l : map.landmarks) {
    if (!heldByWholeMove(map, l)) continue;
    const auto off = surveyOffset(map, l);
    if (!off) continue;
    rows.push_back({safe(l.name),
                    !correctsHeight(l)       ? "Horizontal"
                    : !correctsHorizontal(l) ? "Height"
                                             : "Horizontal and height",
                    difference(off->x()), difference(off->y()), l.hasHeight ? difference(off->z()) : "–",
                    number(off->head<2>().norm())});
  }
  if (rows.empty()) return "";
  return "<h3>Moving the whole map onto control</h3>\n" + table({"Point", "Used for", "ΔE", "ΔN", "ΔH", "Horizontal"}, rows) +
         "<p class=note>What is left, in " + unit.name +
         ", map minus survey. As the last step, the finished map was shifted and turned as a whole onto these points. That does not "
         "bend the path, so what is left shows errors in the shape of the map, in the survey, and in where the points were placed.</p>\n";
}

// Horizontal, height, total and the ratio to the length of the path.
std::string misclosureTable(const Misclosure& c, const LengthUnit& unit) {
  if (c.how == Misclosure::NotMeasured) return "<p>Not measured.</p>\n";
  if (c.how == Misclosure::TooShort) return "<p>Not measured: the recording is too short.</p>\n";
  Rows rows;
  const auto add = [&](const char* name, const Vector3d& v) {
    rows.push_back({name, number(v.head<2>().norm()), number(std::abs(v.z())), number(v.norm()), ratioOf(v.norm(), c.length)});
  };
  if (c.measured()) add("Measured", c.error);
  if (!c.corrected.isZero()) add("Spread along the path", c.corrected);
  if (c.measured() && !c.corrected.isZero()) add("Left", c.left());
  std::string out;
  if (!c.measured()) out += "<p>Not measured: the scans at the end do not match those at the start.</p>\n";
  if (rows.empty()) return out;
  out += table({std::string("In ") + unit.name, "Horizontal", "Height", "Total", "Of the path"}, rows);
  return out + "<p class=note>How far the end of the path was mapped from where the scans show it to be" +
         (c.how == Misclosure::WeakMatch ? ", from a weak match" : "") + ", over " + number(c.length, 1) + " " + unit.label +
         " of path. This is after any loops were closed during mapping, and before Adjust or editing.</p>\n";
}

// The plan, north up.
// Of a plan that is 720 wide. `y`: the bottom of the bar.
std::string scaleBarAndNorth(double size, double scale, double y, const LengthUnit& unit) {
  double bar = std::pow(10, std::floor(std::log10(size / 3)));
  for (const double step : {5.0, 2.0})
    if (bar * step <= size / 3) {
      bar *= step;
      break;
    }
  return format("<path class=bar d='M10 %.1fv8h%.1fv-8'/><text x=%.1f y=%.1f>%g %s</text>\n", y - 8, bar * scale,
                16 + bar * scale, y, bar, unit.label) +
         "<path class=bar d='M700 40v-30m-5 9l5-9l5 9'/><text x=695 y=54>N</text>\n";
}

std::string plan(const Map& map, const LengthUnit& unit) {
  constexpr double kWidth = 720, kMargin = 50, kLongestError = 45;
  std::vector<Vector2d> path;
  const std::size_t every = map.trajectory.size() / 2000 + 1;
  for (std::size_t k = 0; k < map.trajectory.size(); k += every) path.push_back(map.trajectory[k].position.head<2>());
  path.push_back(map.trajectory.back().position.head<2>());
  struct Mark {
    const Landmark* landmark;
    Vector2d at, off;
  };
  std::vector<Mark> marks;
  double worst = 0;
  for (const auto& l : map.landmarks) {
    if (l.seen.empty()) continue;
    Vector2d at = Vector2d::Zero();
    for (const auto& s : l.seen) at += positionOf(map, s).head<2>() / double(l.seen.size());
    const auto off = surveyOffset(map, l);
    marks.push_back({&l, at, off && l.horizontal ? Vector2d(off->head<2>()) : Vector2d(0, 0)});
    worst = std::max(worst, marks.back().off.norm());
  }
  Vector2d low = path[0], high = low;
  for (const auto& p : path) low = low.cwiseMin(p), high = high.cwiseMax(p);
  for (const auto& m : marks) low = low.cwiseMin(m.at), high = high.cwiseMax(m.at);
  const Vector2d size = (high - low).cwiseMax(1);
  const double scale = std::min((kWidth - 2 * kMargin) / size.x(), 620 / size.y());  // pixels per meter
  const double height = size.y() * scale + 2 * kMargin + 30;
  const double left = (kWidth - size.x() * scale) / 2;
  const auto at = [&](const Vector2d& p) {
    return Vector2d(left + (p.x() - low.x()) * scale, kMargin + (high.y() - p.y()) * scale);
  };

  std::string out =
      format("<svg viewBox='0 0 %.0f %.0f' role=img aria-label='Plan of the path and landmarks'>\n<polyline class=path points='",
             kWidth, height);
  for (const auto& p : path) out += format("%.1f,%.1f ", at(p).x(), at(p).y());
  out += "'/>\n";
  const Vector2d first = at(path.front()), last = at(path.back());
  out += format("<circle class=start cx=%.1f cy=%.1f r=5 /><rect class=end x=%.1f y=%.1f width=9 height=9 />\n", first.x(),
                first.y(), last.x() - 4.5, last.y() - 4.5);
  double enlarge = 0;  // of the errors, in round numbers
  if (worst > 1e-4) {
    enlarge = kLongestError / scale / worst;
    const double ten = std::pow(10, std::floor(std::log10(enlarge)));
    enlarge = (enlarge / ten >= 5 ? 5 : enlarge / ten >= 2 ? 2 : 1) * ten;
  }
  for (const auto& m : marks) {
    const Vector2d p = at(m.at);
    if (m.off.norm() > 0) {
      const Vector2d q = p + Vector2d(-m.off.x(), m.off.y()) * enlarge * scale;  // from the map to the surveyed place
      out += format("<line class=error x1=%.1f y1=%.1f x2=%.1f y2=%.1f />", p.x(), p.y(), q.x(), q.y());
    }
    if (!m.landmark->surveyed)
      out += format("<circle class=other cx=%.1f cy=%.1f r=3 />", p.x(), p.y());
    else if (m.landmark->check)
      out += format("<circle class=check cx=%.1f cy=%.1f r=6 />", p.x(), p.y());
    else
      out += format("<path class=control d='M%.1f %.1fl7 12h-14z'/>", p.x(), p.y() - 8);
    out += format("<text x=%.1f y=%.1f>", p.x() + 10, p.y() + 4) + safe(m.landmark->name) + "</text>\n";
  }
  out += scaleBarAndNorth(size.maxCoeff(), scale, height - 14, unit) + "</svg>\n";
  std::string caption = "<p class=note>Green dot: start. Red square: end. ";
  if (std::any_of(marks.begin(), marks.end(), [](const Mark& m) { return m.landmark->surveyed.has_value(); }))
    caption += "Triangle: control point. Circle: check point. ";
  if (enlarge > 0) caption += format("Red lines run from the map to the surveyed position, enlarged %g times. ", enlarge);
  if (!map.origin) caption += "The map is not in survey coordinates, so up is not north. ";
  return caption + "</p>\n" + out;
}

// What the ASPRS standard asks to be said. `a` in meters, from check points.

// The error that 95 of 100 points stay below, as seen from above.
// NSSDA (FGDC-STD-007.3-1998), appendix 3-A: 1.7308 RMSE_r if both axes are equally good, and 2.4477 times their mean if the
// better one has at least 0.6 of the RMSE of the other. Beyond that it has none; 1.96 RMSE_r is then the most it can be.
// Whoever holds this report can tell whether a trail that is shown later is the same up to here.
std::string trailText(const AuditTrail& trail) {
  if (trail.empty()) return "";
  const auto steps = trail.steps();
  return std::to_string(steps.size()) + (steps.size() == 1 ? " step" : " steps") + ", kept with the map" +
         (steps.back().step == "save" ? "" : ", not all of them saved yet") +
         ". Fingerprint of the last: " + safe(trail.fingerprint());
}

std::string rebuiltText(const RebuildRecord& r, const LengthUnit& unit) {
  std::string out = "The recording, read again and placed along the path: " + std::to_string(r.scans) + " scans" +
                    (r.everyScan ? "" : ", keyframes only");
  if (r.missing > 0) out += "; " + std::to_string(r.missing) + " more could not be read";
  const std::string since = r.pathChanged
                                ? ". The path was changed after the points were rebuilt: they moved with their keyframes, "
                                  "in blocks, and are less exactly placed than a new rebuild would make them. Rebuild from "
                                  "the recording again"
                                : "";
  if (r.spacing <= 0) return out + ". Not thinned" + since;
  return out + ". Thinned to one measured point in each cube with sides of " + number(r.spacing / unit.meters) + " " +
         unit.label + ", the one measured from closest by" + since;
}

// How Adjust works and with which numbers, for this map. The whole of it is in docs/guide/methodology.md.
std::string methodSection(const Map& map) {
  const auto& history = map.history;
  std::size_t flat = 0, up = 0, ties = 0, sightings = 0;
  for (const auto& l : map.landmarks) {
    if (!l.used || l.seen.empty()) continue;
    flat += correctsHorizontal(l), up += correctsHeight(l), ties += !l.surveyed;
    sightings += l.seen.size();
  }
  std::string out =
      "<h2>Method of adjustment</h2>\n<p>The path was corrected after the survey by weighted least squares on a factor graph. The "
      "unknowns are the position and attitude <b>T</b><sub>k</sub> of the scanner at each keyframe and the position "
      "<b>l</b><sub>i</sub> of each landmark. Adjust finds those that make the sum of the squares of all differences, each "
      "divided by its standard deviation σ, as small as possible:</p>\n<table class=facts>\n";
  const auto row = [&](const std::string& what, const std::string& formula, const std::string& sigma) {
    out += "<tr><th>" + what + "</th><td>" + formula + "</td><td>" + sigma + "</td></tr>\n";
  };
  const LengthUnit unit = unitOf(map.units, map.epsg);
  const bool metric = unit.meters == 1;
  const std::string name = metric ? "meters" : unit.label;
  const auto each = [&](double meters) { return format("σ = %.3f %s on each axis", meters / unit.meters, name.c_str()); };
  // The weights are made from the step in meters, whatever the map is shown in.
  const std::string step = metric ? "step in meters" : format("%.4f × step in %s", unit.meters, unit.label);
  row("Steps of the path", "Log(<b>Z</b><sub>k</sub><sup>−1</sup> <b>T</b><sub>k−1</sub><sup>−1</sup> <b>T</b><sub>k</sub>)",
      format("σ = %.3f %s · √s and %.3f radians · √s, with s = %s + turn in radians + %.2f", trust::kStepMeters / unit.meters,
             name.c_str(), trust::kStepRadians, step.c_str(), trust::kStepLeast));
  row("Landmarks seen by a scan", "<b>T</b><sub>k</sub><sup>−1</sup> <b>l</b><sub>i</sub> − <b>m</b><sub>ik</sub>",
      each(trust::kSightingMeters));
  row("Surveyed control", "<b>l</b><sub>i</sub> − <b>p</b><sub>i</sub>, only the parts ticked: E and N, H, or all",
      each(trust::kSurveyMeters));
  row("Level of the first keyframe", "roll and pitch as mapped", format("σ = %.3f radians", trust::kLevelRadians));
  out +=
      "</table>\n<p><b>Z</b><sub>k</sub> is the step between two keyframes as mapped from lidar and IMU, <b>m</b><sub>ik</sub> where "
      "scan k saw landmark i, and <b>p</b><sub>i</sub> its surveyed coordinates. First the map is shifted and turned about the "
      "vertical onto the control, without tilt or scale. Then the sum is minimized with the Levenberg-Marquardt method (GTSAM), "
      "and every map point moves with the keyframe that measured it: <b>x</b>′ = <b>T</b>′<sub>k</sub> "
      "<b>T</b><sub>k</sub><sup>−1</sup> <b>x</b>. Check points take no part.</p>\n";
  if (map.unadjusted.empty())
    out += "<p>The path was edited or corrected again after Adjust, so its figures are not repeated here.</p>\n";
  else
    out += "<p>In this map: " + std::to_string(map.trajectory.size()) + " keyframes, " + std::to_string(sightings) +
           (sightings == 1 ? " sighting" : " sightings") + " of landmarks, control for " + std::to_string(flat) +
           " horizontally and " + std::to_string(up) + " in height" +
           (ties > 0 ? ", and " + std::to_string(ties) + " landmarks without coordinates that tie visits together" : "") +
           ".</p>\n";
  if (const auto t = globalTest(map)) {
    out += facts({{"Weighted sum of squares", number(t->sumOfSquares, 3)},
                  {"Redundancy", std::to_string(t->redundancy)},
                  {"Variance factor", format("%.4f", t->factor())},
                  {"Expected sum, 95% (χ²)", number(t->low, 2) + " to " + number(t->high, 2)}});
    out +=
        t->sumOfSquares > t->high
            ? "<p class=warn>Global test failed: control, scans and path contradict each other more than the standard deviations "
              "above allow. Look for a mistyped, misplaced or badly surveyed point before using this map.</p>\n"
        : t->sumOfSquares < t->low
            ? "<p class=note>Global test: everything agrees better than the standard deviations above expect. They are cautious for this "
              "map, so the estimated accuracy is too. It is not a measured accuracy.</p>\n"
            : "<p class=note>Global test passed: everything agrees as well as the standard deviations above expect.</p>\n";
  }
  const double scale = history.localized ? history.localized->scale : 1;
  if (history.localized)
    out += "<p>The map was localized: turned about the vertical and shifted" +
           (scale != 1 ? format(", and scaled horizontally by %.6f,", scale) : std::string()) +
           " onto control, by unweighted least squares, without bending or tilting it.</p>\n";
  if (history.movedWhole)
    out +=
        "<p>Last, the finished map was shifted and turned about the vertical as a whole onto control, by unweighted least squares, "
        "without bending it.</p>\n";
  return out +
         "<p class=note>The standard deviations are fixed in the program. They were not taken from the survey of the control, nor "
         "estimated from this map. " +
         (scale != 1 ? "Localizing scaled distances seen from above, but not heights, as said above. "
                     : "No scale is estimated: distances are as measured, not reduced to the grid. ") +
         "The accuracy of the map is what independent check points show.</p>\n";
}

struct Line {
  const char* name;
  std::vector<std::pair<double, double>> points;
  bool dots = false;  // mark each point
};
// Up to three lines over the distance along the path.
std::string graph(const std::vector<Line>& lines, const std::string& about, const LengthUnit& unit) {
  constexpr double kWidth = 720, kHeight = 190, kLeft = 62, kRight = 708, kTop = 28, kBottom = 160;
  constexpr const char* kColors[] = {"#257de0", "#f47230", "#00b894"};
  double low = 1e300, high = -1e300, from = 1e300, to = -1e300;
  for (const auto& l : lines)
    for (const auto& [x, y] : l.points)
      from = std::min(from, x), to = std::max(to, x), low = std::min(low, y), high = std::max(high, y);
  if (!(to > from)) return "";
  if (high - low < 0.004) low -= 0.002, high += 0.002;  // do not blow up what is only rounding
  const double room = 0.05 * (high - low);
  low -= room, high += room;
  const auto step = [](double range, int most) {
    const double raw = range / most, ten = std::pow(10, std::floor(std::log10(raw)));
    return raw <= ten ? ten : raw <= 2 * ten ? 2 * ten : raw <= 5 * ten ? 5 * ten : 10 * ten;
  };
  const auto digits = [](double s) { return std::max(0, int(std::ceil(-std::log10(s) - 1e-9))); };
  const auto px = [&](double x) { return kLeft + (x - from) / (to - from) * (kRight - kLeft); };
  const auto py = [&](double y) { return kBottom - (y - low) / (high - low) * (kBottom - kTop); };
  std::string out = format("<svg class=graph viewBox='0 0 %.0f %.0f' role=img aria-label='", kWidth, kHeight) + about + "'>\n";
  const double sy = step(high - low, 5), sx = step(to - from, 8);
  for (double i = std::ceil(low / sy); i * sy <= high; ++i)
    out += format("<path class=%s d='M%.0f %.1fH%.0f'/><text x=%.0f y=%.1f text-anchor=end>%.*f</text>\n",
                  i == 0 ? "zero" : "grid", kLeft, py(i * sy), kRight, kLeft - 6, py(i * sy) + 4, digits(sy), i * sy + 0.0);
  for (double i = std::ceil(from / sx); i * sx <= to; ++i)
    out += format("<text x=%.1f y=%.0f text-anchor=middle>%.*f</text>\n", px(i * sx), kBottom + 16, digits(sx), i * sx);
  double at = kLeft;
  for (std::size_t n = 0; n < lines.size() && n < 3; ++n) {
    out += format("<path d='M%.0f 12h14' stroke='%s' stroke-width=2 /><text x=%.0f y=16>%s</text>\n", at, kColors[n], at + 18,
                  lines[n].name);
    at += 110;
    out += format("<polyline fill=none stroke='%s' stroke-width=1.4 points='", kColors[n]);
    const std::size_t every = lines[n].points.size() / 1500 + 1;
    for (std::size_t i = 0; i < lines[n].points.size(); i += every)
      out += format("%.1f,%.1f ", px(lines[n].points[i].first), py(lines[n].points[i].second));
    out += "'/>\n";
    if (lines[n].dots)
      for (const auto& [x, y] : lines[n].points)
        out += format("<circle fill='%s' cx=%.1f cy=%.1f r=3 />", kColors[n], px(x), py(y));
  }
  return out +
         format("<text x=%.0f y=16 text-anchor=end>In %s, by %s along the path</text>\n</svg>\n", kRight, unit.label, unit.label);
}

std::string hex(const Vector3d& color) {  // each from 0 to 1
  const auto part = [&](int i) { return int(std::lround(255 * color[i])); };
  return format("#%02x%02x%02x", part(0), part(1), part(2));
}

// The path with a line beside it at each keyframe, colored by how far that moved.
std::string shiftPicture(const Map& map, const PathShift& shift, ShiftPart part, const LengthUnit& unit) {
  constexpr double kWidth = 720, kMargin = 50, kTallest = 270;  // two fit on a printed page
  constexpr std::size_t kMostLines = 800;                       // more could not be told apart
  const auto summary = summarize(shift, part);
  const double largest = std::max(std::abs(summary.largest), 1e-6);
  const int enlarged = enlargementFor(shift);
  Vector2d low = shift.after[0].head<2>(), high = low;
  for (const auto& p : shift.after) low = low.cwiseMin(p.head<2>()), high = high.cwiseMax(p.head<2>());
  const Vector2d size = (high - low).cwiseMax(1);
  const double scale = std::min((kWidth - 2 * kMargin) / size.x(), kTallest / size.y());
  const double height = size.y() * scale + 2 * kMargin + 30, left = (kWidth - size.x() * scale) / 2;
  const auto at = [&](const Vector3d& p) {
    return Vector2d(left + (p.x() - low.x()) * scale, kMargin + (high.y() - p.y()) * scale);
  };
  std::vector<std::size_t> shown;
  const std::size_t every = (shift.after.size() - 1) / kMostLines + 1;
  for (std::size_t i = 0; i < shift.after.size(); ++i)
    if (i % every == 0 || i == summary.largestAt || i + 1 == shift.after.size()) shown.push_back(i);

  const bool up = part == ShiftPart::Height;
  std::string out = format("<svg viewBox='0 0 %.0f %.0f' role=img aria-label='%s of each part of the path'>\n", kWidth, height,
                           up ? "Change of height" : "Movement");
  const auto line = [&](const char* kind, double progress) {
    std::string text = format("<polyline class=%s points='", kind);
    for (const auto i : shown) {
      const Vector2d p = at(drawnAt(shift, i, enlarged, progress));
      text += format("%.1f,%.1f ", p.x(), p.y());
    }
    return text + "'/>\n";
  };
  out += line("was", 0);
  for (const auto i : shown) {
    const double moved = shift.moved(i, part);
    const Vector2d p = at(shift.after[i]), q = at(shift.after[i] + enlarged * moved * besideAt(shift, i));
    out += format("<line class=shift x1=%.1f y1=%.1f x2=%.1f y2=%.1f stroke='", p.x(), p.y(), q.x(), q.y()) +
           hex(shiftColor(part, moved / largest)) + "'/>\n";
  }
  out += line("now", 1);
  for (const auto& l : map.landmarks) {
    if (!l.surveyed || l.seen.empty()) continue;
    const Vector2d p = at(positionOf(map, l.seen[0]));
    out += l.check ? format("<circle class=check cx=%.1f cy=%.1f r=5 />", p.x(), p.y())
                   : format("<path class=control d='M%.1f %.1fl6 10h-12z'/>", p.x(), p.y() - 7);
    out += format("<text x=%.1f y=%.1f>", p.x() + 9, p.y() + 4) + safe(l.name) + "</text>\n";
  }
  // The scale of the colors, at the bottom right.
  constexpr double kLeft = 440, kLong = 240;
  const double y = height - 34;
  const std::string name = up ? "shift-height" : "shift-all";
  out += "<defs><linearGradient id=" + name + ">";
  for (int i = 0; i <= 8; ++i) {
    out += format("<stop offset=%.3f stop-color='", i / 8.) + hex(shiftColor(part, up ? i / 4. - 1 : i / 8.)) + "'/>";
  }
  out += format("</linearGradient></defs><rect x=%.0f y=%.1f width=%.0f height=10 fill='url(#%s)'/>\n", kLeft, y, kLong,
                name.c_str());
  const std::vector<double> ends = up ? std::vector<double>{-largest, 0, largest} : std::vector<double>{0, largest / 2, largest};
  for (std::size_t i = 0; i < 3; ++i)
    out += format("<text x=%.0f y=%.1f text-anchor=middle>", kLeft + kLong * double(i) / 2, y + 24) +
           (up ? difference(ends[i]) : number(ends[i])) + (i == 2 ? std::string(" ") + unit.label : "") + "</text>";
  return out + "\n" + scaleBarAndNorth(size.maxCoeff(), scale, height - 14, unit) + "</svg>\n";
}

// How Adjust moved the path. Empty if the map does not say where it was.
std::string shiftSection(const Map& map, const LengthUnit& unit) {
  if (map.unadjusted.size() != map.trajectory.size()) return {};
  const auto shift = pathShift(map.unadjusted, map.origin, map.trajectory, map.origin);
  if (!shift) return {};
  std::string out = "<h2>Path shift</h2>\n";
  const auto all = summarize(*shift, ShiftPart::Total), flat = summarize(*shift, ShiftPart::Horizontal),
             up = summarize(*shift, ShiftPart::Height);
  if (all.largest * unit.meters < 5e-4) return out + "<p>Adjust left the path where it was.</p>\n";
  const auto row = [&](const char* name, const ShiftSummary& s, bool sign) {
    return std::vector<std::string>{name,
                                    sign ? difference(s.largest) : number(s.largest),
                                    std::to_string(shift->keyframe[s.largestAt]),
                                    number(shift->along[s.largestAt], 1),
                                    sign ? difference(s.mean) : number(s.mean),
                                    number(s.rms)};
  };
  out += "<p>How far Adjust moved each part of the path, after the whole map had been put in its place.</p>\n" +
         table({"In " + std::string(unit.name), "Largest", "At keyframe", "Along the path", "Mean", "RMS"},
               {row("All movement", all, false), row("Horizontal", flat, false), row("Height", up, true)}) +
         format("<p>Heading changed by up to %.3f°.</p>\n", std::abs(all.turned));
  const int enlarged = enlargementFor(*shift);
  const std::string larger = enlarged > 1 ? "drawn " + std::to_string(enlarged) + " times larger than true" : "true to scale";
  out += "<h3>All movement</h3>\n<p class=note>The line at each keyframe is as long as it moved, " + larger +
         ", and colored by the scale. Black: path now. Gray: path before Adjust, " + larger + ".</p>\n" +
         shiftPicture(map, *shift, ShiftPart::Total, unit);
  out +=
      "<h3>Change of height</h3>\n<p class=note>Red went up, blue went down. Along the way the scanner went, lines to the left are up "
      "and lines to the right are down, " +
      larger + ".</p>\n" + shiftPicture(map, *shift, ShiftPart::Height, unit);
  std::vector<Line> lines{{"Horizontal", {}}, {"Height", {}}};
  for (std::size_t i = 0; i < shift->after.size(); ++i) {
    lines[0].points.emplace_back(shift->along[i], shift->moved(i, ShiftPart::Horizontal));
    lines[1].points.emplace_back(shift->along[i], shift->moved(i, ShiftPart::Height));
  }
  return out + "<h3>Along the path</h3>\n" + graph(lines, "Movement along the path", unit) +
         "<p class=note>This is what the correction did, not how accurate the map is: only independent check points show that. A sudden "
         "jump, or one short stretch that moved far, can mean that a control point there is wrong.</p>\n";
}

// The path against a reference, with everything of `c` in meters.
std::string comparisonSection(const Comparison& c, const std::string& reference, const std::string& system,
                              const std::vector<double>& traveled, const LengthUnit& unit) {
  Rows rows;
  const auto add = [&](const char* name, const Spread& s, double of, int digits) {
    rows.push_back({name, number(s.mean / of, digits), number(s.median / of, digits), number(s.rmse / of, digits),
                    number(s.within95 / of, digits), number(s.largest / of, digits)});
  };
  add("Horizontal", c.horizontal, unit.meters, 3);
  add("Easting", c.east, unit.meters, 3);
  add("Northing", c.north, unit.meters, 3);
  add("Height", c.height, unit.meters, 3);
  add("Along the path", c.along, unit.meters, 3);
  add("Across the path", c.across, unit.meters, 3);
  if (std::any_of(c.at.begin(), c.at.end(), [](const Difference& d) { return std::isfinite(d.heading); }))
    add("Heading (°)", c.heading, M_PI / 180, 3);
  std::string out = "<h3>Compared with " + safe(reference.empty() ? "a reference" : reference) + "</h3>\n" +
                    table({std::string("In ") + unit.name, "Mean", "Median", "RMSE", "95%", "Largest"}, rows);
  std::vector<Line> lines{{"Easting", {}}, {"Northing", {}}, {"Height", {}}};
  for (const auto& d : c.at)
    for (int i = 0; i < 3; ++i) lines[std::size_t(i)].points.emplace_back(traveled[d.keyframe], d.offset[i] / unit.meters);
  out += graph(lines, "Difference from the reference along the path", unit);
  if (!c.drift.empty()) {
    Rows drift;
    for (const auto& d : c.drift)
      drift.push_back(
          {number(d.meters / unit.meters, 0), number(d.change.median / unit.meters), number(d.change.within95 / unit.meters)});
    out += table({"Drift over (" + std::string(unit.label) + ")", "Typical", "95%"}, drift);
  }
  return out + "<p class=note>Path minus reference, at " + std::to_string(c.at.size()) + " of " +
         std::to_string(traveled.size()) + " positions. " +
         (c.fitted ? "The path was first turned and shifted onto the reference, so this compares its shape only. " : "") +
         (system.empty() ? "" : "Its coordinates were converted from " + safe(system) + ". ") +
         "The difference includes the errors of the reference. It is not an independent check if the path was placed with or "
         "corrected to this reference." +
         (c.drift.empty() ? "" : " Drift: how much the difference changes over so much of the path.") + "</p>\n";
}

// How far the scans are from the surveyed points, along the path. `errors` in meters.
std::string pointErrorSection(const std::vector<PointError>& errors, const PathHistory& history, const LengthUnit& unit) {
  if (errors.empty()) return "";
  const std::string label = std::string(" (") + unit.label + ")";
  const bool adjusted = errors.front().before.has_value();
  // Already before the last Adjust, or edited since.
  const bool bent = history.corrected || !history.landmarks.empty() || (!adjusted && !history.lastAdjust.empty());
  const auto offset = [&](double v) { return difference(v / unit.meters); };
  const auto height = [&](const PointError& e, double v) { return e.hasHeight ? offset(v) : std::string("–"); };
  const auto passOf = [](const PointError& e) {
    return e.passes == 1 ? safe(e.name) : safe(e.name) + ", pass " + std::to_string(e.pass);
  };

  Rows summary, rows;
  const auto summarize = [&](const std::string& name, const auto& wanted, bool before) {
    std::vector<double> flat, up;
    const PointError* worst = nullptr;
    double most = -1;
    std::size_t passes = 0;
    for (const auto& e : errors) {
      if (!wanted(e)) continue;
      const Vector3d v = before ? *e.before : e.error;
      const double plan = v.head<2>().norm(), height = std::abs(v.z());
      ++passes;
      if (e.horizontal) flat.push_back(plan / unit.meters);
      if (e.countsHeight()) up.push_back(height / unit.meters);
      const double size = std::hypot(e.horizontal ? plan : 0, e.countsHeight() ? height : 0);
      if (size > most) most = size, worst = &e;
    }
    if (!worst) return;
    const Spread h = lio_sam_offline::spreadOf(flat), z = lio_sam_offline::spreadOf(up);
    summary.push_back({name, std::to_string(passes), flat.empty() ? "–" : number(h.median),
                       flat.empty() ? "–" : number(h.largest), up.empty() ? "–" : number(z.median),
                       up.empty() ? "–" : number(z.largest), passOf(*worst)});
  };
  const auto isControl = [](const PointError& e) { return !e.check; };
  const auto isCheck = [](const PointError& e) { return e.check && !e.shaped; };
  const auto isSpoiled = [](const PointError& e) { return e.check && e.shaped; };
  const auto isAny = [](const PointError&) { return true; };
  if (adjusted) summarize(bent ? "The path before the last Adjust" : "The path itself, before Adjust", isAny, true);
  summarize(adjusted ? "Control points, after Adjust" : "Control points", isControl, false);
  summarize(adjusted ? "Check points, after Adjust" : "Check points", isCheck, false);
  summarize("Check points that are not independent", isSpoiled, false);
  std::string out = "<h2>Trajectory errors at surveyed points</h2>\n" +
                    table({std::string("In ") + unit.name, "Passes", "Horizontal, typical", "Horizontal, largest",
                           "Height, typical", "Height, largest", "Largest at"},
                          summary);

  for (const auto& e : errors)
    rows.push_back({safe(e.name),
                    !e.check   ? (!e.horizontal                ? "Control, height only"
                                  : e.hasHeight && !e.vertical ? "Control, horizontal only"
                                                               : "Control")
                    : e.shaped ? "Check, not independent"
                               : "Check",
                    e.passes == 1 ? "1" : std::to_string(e.pass) + " of " + std::to_string(e.passes), number(e.sinceStart, 1),
                    number(e.distance / unit.meters, 1), number(e.range / unit.meters, 1), offset(e.error.x()),
                    offset(e.error.y()), height(e, e.error.z()), offset(e.ahead), offset(e.left)});
  out += std::string(adjusted ? "<h3>After Adjust</h3>\n" : "") +
         table({"Point", "Used as", "Pass", "Time (s)", "Along path" + label, "Range" + label, "ΔE", "ΔN", "ΔH", "Ahead", "Left"},
               rows);
  if (adjusted) {
    Rows were;
    for (const auto& e : errors)
      were.push_back({passOf(e), number(e.distance / unit.meters, 1), offset(e.before->x()), offset(e.before->y()),
                      height(e, e.before->z()), number(e.before->head<2>().norm() / unit.meters)});
    out += "<h3>Before Adjust</h3>\n" + table({"Point", "Along path" + label, "ΔE", "ΔN", "ΔH", "Horizontal"}, were);
  }

  std::vector<Line> flat{{"Now", {}, true}}, up{{"Now", {}, true}};
  if (adjusted) flat.push_back({"Before Adjust", {}, true}), up.push_back({"Before Adjust", {}, true});
  for (const auto& e : errors)
    for (std::size_t i = 0; i < flat.size(); ++i) {
      const Vector3d v = (i == 0 ? e.error : *e.before) / unit.meters;
      if (e.horizontal) flat[i].points.emplace_back(e.distance / unit.meters, v.head<2>().norm());
      if (e.countsHeight()) up[i].points.emplace_back(e.distance / unit.meters, v.z());
    }
  if (const auto g = graph(flat, "Horizontal error at the surveyed points along the path", unit); !g.empty())
    out += "<h3>Horizontal error along the path</h3>\n" + g;
  if (const auto g = graph(up, "Height error at the surveyed points along the path", unit); !g.empty())
    out += "<h3>Height error along the path</h3>\n" + g;

  if (const auto g = growingError(errors))
    out += "<p class=warn>The " + std::string(g->height ? "height" : "horizontal") + " error " +
           (adjusted ? "before Adjust " : "") + "keeps growing from " + passOf(errors[g->first]) + " (" +
           number(errors[g->first].distance / unit.meters, 0) + " " + unit.label + " along the path) to " +
           passOf(errors[g->last]) + " (" + number(errors[g->last].distance / unit.meters, 0) + " " + unit.label + "): from " +
           number(g->from / unit.meters) + " to " + number(g->to / unit.meters) + " " + unit.label +
           ". That is how drift looks. More control points help most there.</p>\n";
  return out +
         "<p class=note>One line for each time that the scanner passed a point and it was placed in the map. Δ is map minus "
         "survey. Ahead and left: the same error seen in the direction of travel. Range: from the scanner to the point. " +
         (adjusted ? std::string("Before: with the map only turned and shifted into place") +
                         (bent ? ". " : ", so this is the error of the path itself. ") +
                         "Adjust pulls the map onto the control points; afterward only independent check points are a fair test. "
                   : "") +
         (history.corrected
              ? "The path had been corrected to a reference trajectory, so all these errors are what was left after that. "
          : bent ? "Earlier adjustments had already bent the path, so all these errors are what was left after them. "
                 : "") +
         (history.movedWhole ? "Last, the whole map was shifted and turned onto control points, which does not change its shape. "
                             : "") +
         "The errors include how exactly each point was picked in the map, and the errors of the survey.</p>\n";
}

}  // namespace

std::string asprsStatements(const Accuracy& a, double surveyHorizontal, double surveyHeight, const LengthUnit& unit) {
  // The classes are named as the standard names them, in centimeters. What was measured is in the map's unit.
  const auto measured = [&](double meters) {
    return unit.meters == 1 ? format("%.1f cm", 100 * meters) : format("%.3f %s", meters / unit.meters, unit.label);
  };
  constexpr std::size_t kFull = 30;
  const char* const name = "ASPRS Positional Accuracy Standards for Digital Geospatial Data, Edition 2, Version 2 (2024)";
  const auto statement = [&](std::size_t points, double meters, const char* symbol, const char* kind, const char* found) {
    const std::string accuracyClass = std::to_string(asprsClass(meters)), value = measured(meters);
    const std::string of = "RMSE<sub>" + std::string(symbol) + "</sub>";
    if (points >= kFull)
      return "This data set was tested to meet " + std::string(name) + " for a " + accuracyClass + " cm " + of + " " + kind +
             " Accuracy Class. The " + found + " was found to be " + of + " = " + value + ".";
    return "This data set was tested as required by " + std::string(name) +
           ". Although the Standards call for a minimum of thirty (30) checkpoints, this test was performed using ONLY " +
           std::to_string(points) + (points == 1 ? " checkpoint" : " checkpoints") + ". This data set was produced to meet a " +
           accuracyClass + " cm " + of + " " + kind + " Accuracy Class. The " + found + " was found to be " + of + " = " + value +
           " using the reduced number of checkpoints.";
  };
  const double flat = std::hypot(a.horizontal, surveyHorizontal), up = std::hypot(a.height, surveyHeight);
  std::string out = "<blockquote>";
  if (a.horizontals > 0)
    out +=
        "<p>" + statement(a.horizontals, flat, "H", "Horizontal Positional", "tested horizontal positional accuracy") + "</p>\n";
  if (a.heights > 0) {
    out += "<p>" + statement(a.heights, up, "V", "Vertical", "Non-Vegetated Vertical Accuracy (NVA)") + "</p>\n";
    if (a.horizontals > 0)
      out += "<p>" +
             statement(std::min(a.horizontals, a.heights), std::hypot(flat, up), "3D", "Three-Dimensional Positional",
                       "tested three-dimensional accuracy") +
             "</p>\n";
  }
  out +=
      "</blockquote>\n<p class=note>The class is the tested value rounded up to a whole centimeter; compare it with the one your project asks for. ";
  out +=
      surveyHorizontal > 0 || surveyHeight > 0
          ? "The accuracy of the check points' own survey is included: " + measured(surveyHorizontal) + " horizontal, " +
                measured(surveyHeight) + " in height. "
          : std::string(
                "The accuracy of the check points' own survey was not given, so it is not included, although the standard asks for that. ");
  return out +
         (a.heights > 0
              ? "Vertical accuracy holds for open, hard ground, if that is where the check points are: the standard wants them on even "
                "ground, preferably " +
                    std::string(unit.meters == 1 ? "three meters" : "10 US ft") +
                    " or more from walls, poles and other abrupt changes of height. "
              : "") +
         "</p>\n";
}

Horizontal95 horizontal95(const Accuracy& a) {
  const double low = std::min(a.x, a.y), high = std::max(a.x, a.y);
  if (low >= 0.6 * high) return {2.4477 * 0.5 * (a.x + a.y), false};
  return {1.96 * a.horizontal, true};
}

int asprsClass(double meters) { return int(std::max(1.0, std::ceil(100 * meters - 0.05))); }

bool farBeyond(double error, double rmse, std::size_t n) {
  if (n < 3) return false;
  const double others = std::sqrt(std::max(0.0, rmse * rmse * double(n) - error * error) / double(n - 1));
  return (error > 3 * rmse && error > 0.001) || (error > 6 * others && error > 0.01);
}

bool leans(double mean, double rmse, std::size_t n) {
  return n >= 5 && rmse > 0.001 && std::abs(mean) > rmse * std::max(0.25, 2 / std::sqrt(double(n)));
}

Accuracy accuracy(const Map& map, bool checkPoints) {
  Accuracy out;
  Vector3d sum = Vector3d::Zero(), total = Vector3d::Zero();
  for (const auto& l : map.landmarks) {
    if (!isSurveyed(l, checkPoints)) continue;
    const auto off = surveyOffset(map, l);
    if (!off) continue;
    const Vector3d counts(l.horizontal, l.horizontal, l.hasHeight && l.vertical);
    sum += off->cwiseAbs2().cwiseProduct(counts), total += off->cwiseProduct(counts);
    ++out.points;
    out.horizontals += l.horizontal;
    out.heights += l.hasHeight && l.vertical;
  }
  if (out.horizontals > 0) {
    const double n = double(out.horizontals);
    out.x = std::sqrt(sum.x() / n), out.y = std::sqrt(sum.y() / n);
    out.horizontal = std::hypot(out.x, out.y);
    out.mean.head<2>() = total.head<2>() / n;
  }
  if (out.heights > 0) out.height = std::sqrt(sum.z() / double(out.heights)), out.mean.z() = total.z() / double(out.heights);
  return out;
}

std::string surveyReport(const Map& inMeters, const ReportDetails& details) {
  if (inMeters.trajectory.size() < 2) throw std::runtime_error("this map has no path to report on; process the bag again");
  const LengthUnit unit = unitOf(inMeters.units, inMeters.epsg);
  const std::string m = std::string(" ") + unit.label;
  const Map map = inUnits(inMeters, unit.meters);
  const auto& path = map.trajectory;
  const Vector3d origin = map.origin.value_or(Vector3d::Zero());
  const Accuracy control = accuracy(map, false), check = accuracy(map, true);

  std::vector<double> traveled{0};
  Vector3d low = path[0].position, high = low;
  for (std::size_t k = 1; k < path.size(); ++k) {
    traveled.push_back(traveled.back() + (path[k].position - path[k - 1].position).norm());
    low = low.cwiseMin(path[k].position), high = high.cwiseMax(path[k].position);
  }
  const double length = traveled.back(), duration = double(nanoseconds(path.back()) - nanoseconds(path[0])) * 1e-9;
  double moved = 0;
  for (std::size_t k = 0; k < map.unadjusted.size(); ++k)
    moved = std::max(moved, (map.unadjusted[k].position - path[k].position).norm());
  const std::string system = map.origin && map.epsg != 0 ? safe(crsName(map.epsg)) + " (EPSG:" + std::to_string(map.epsg) + ")"
                             : map.origin                ? "That of the control points; its name was not given"
                                          : std::string("None: ") + unit.name + " from where the recording started";
  const auto& all = map.landmarks;
  const auto& history = map.history;
  const bool fitted = !history.landmarks.empty() || !history.lastAdjust.empty() ||
                      std::any_of(all.begin(), all.end(), [](const Landmark& l) { return l.used; });
  const bool whole = history.movedWhole;
  std::string placedBy = "Not placed: see Coordinate system";
  const std::size_t placing = history.placedBy.size();
  const bool byHeight =
      std::any_of(history.placedBy.begin(), history.placedBy.end(), [](const ShapingPoint& p) { return p.hasHeight; });
  const std::string none = history.leveledBy.empty() ? "; no landmarks" : "";
  if (map.origin && placing > 0)
    placedBy = std::to_string(placing) + (placing == 1 ? " control point" : " control points") +
               (history.placed ? " and a reference trajectory" : "");
  else if (history.placed)
    placedBy = "A reference trajectory" + none;
  else if (map.origin && map.epsg != 0)
    placedBy = "GPS in the recording" + none;
  else if (map.origin)
    placedBy = "Control points that have changed since";
  if (const std::size_t n = history.leveledBy.size(); map.origin && n > 0)
    placedBy += (whole && byHeight ? "; heights also from " : "; heights from ") + std::to_string(n) +
                (n == 1 ? " control point" : " control points");
  char written[40] = "";
  if (details.written != 0) std::strftime(written, sizeof written, "%Y-%m-%d %H:%M %Z", std::localtime(&details.written));

  std::string out =
      "<!DOCTYPE html>\n<html lang=en><head><meta charset=utf-8><meta name=viewport content='width=device-width'><title>Survey report" +
      (details.project.empty() ? "" : ": " + safe(details.project)) + "</title><style>" + kStyle +
      "</style></head><body>\n<h1>Survey report</h1>\n";
  out += facts({{"Project", safe(details.project)},
                {"Client", safe(details.client)},
                {"Surveyor", safe(details.surveyor)},
                {"Report written", written},
                {"Map", safe(details.map)},
                {"Recording", safe(details.recording)},
                {"Sensor", safe(details.sensor)},
                {"Coordinate system", system},
                {"Units", unit.meters == 1 ? "Meters" : "US survey feet (1 foot = 1200/3937 meter)"},
                {"Placed on Earth by", placedBy},
                {"Heights", !map.origin                  ? ""
                            : !history.leveledBy.empty() ? "Those of the control points"
                            : history.placed && byHeight ? "Those of the control points and the reference trajectory"
                            : history.placed             ? "Those of the reference trajectory"
                            : byHeight                   ? "Those of the control points"
                            : placing > 0 && whole       ? "As they were before: no control point corrects them"
                            : placing > 0   ? "Not measured: no control point had one, so they are as they were before Adjust"
                            : map.epsg != 0 ? "Above the WGS 84 ellipsoid, not sea level"
                                            : ""},
                {"Method", std::string("Lidar and IMU mapping (LIO-SAM)") +
                               (history.corrected ? ", then corrected to a reference trajectory" : "") +
                               (history.edited && !map.unadjusted.empty() ? ", then edited by hand" : "") +
                               (!map.unadjusted.empty()        ? ", then adjusted to landmarks"
                                : !history.corrected && fitted ? ", then adjusted to landmarks and edited"
                                : history.edited               ? ", then edited"
                                                               : "") +
                               (history.edited && map.unadjusted.empty() ? " by hand" : "") +
                               (whole ? ", then moved as a whole onto control points" : "") +
                               (!history.localized ? std::string()
                                : history.localized->scale == 1
                                    ? std::string(", then localized")
                                    : format(", then localized and scaled horizontally by %.6f", history.localized->scale))},
                {"Audit trail", trailText(map.audit)},
                {"Notes", safe(details.notes)}});

  std::string notUsed, forGood, lastUsed, placers, edited;
  std::size_t left = 0;  // control points that Adjust can use
  for (const auto& l : all) {
    if (!l.surveyed || l.seen.empty()) continue;
    const auto add = [&](std::string& names) { names += (names.empty() ? "" : ", ") + safe(l.name); };
    if (!l.check) {
      left += correctsHorizontal(l);
      if (!l.used && !heldByWholeMove(map, l)) add(notUsed);
      continue;
    }
    switch (influenceOf(map, l)) {
      case Influence::ForGood: add(forGood); break;
      case Influence::LastAdjust: add(lastUsed); break;
      case Influence::Placed: add(placers); break;
      case Influence::Edited: add(edited); break;
      case Influence::None: break;
    }
  }
  const bool independent = forGood.empty() && lastUsed.empty() && placers.empty() && edited.empty();
  out += "<h2>Accuracy</h2>\n" + accuracyTable(map.origin ? control : Accuracy{}, map.origin ? check : Accuracy{},
                                               notUsed.empty() && !whole, independent, unit);
  const auto warn = [&](const std::string& text) { out += "<p class=warn>" + text + "</p>\n"; };
  if (!forGood.empty())
    warn("Not independent: " + forGood +
         " helped to bend the path before being a check point, and adjusting again does not undo that. For a real check, make "
         "the map again from one that has not been corrected or edited since, with it as a check point from the start.");
  const std::string again = left >= 2 ? "Adjust the map again." : "Adjust the map again, to at least two other control points.";
  const std::string redo = whole ? "Move the map onto the other control points again." : again;
  if (!lastUsed.empty()) warn("Not independent: Adjust used " + lastUsed + " before it became a check point. " + again);
  if (!placers.empty())
    warn("Not independent: the map was shifted and turned onto " + placers + " before it became a check point. " + redo);
  if (!edited.empty())
    warn("Not known to be independent: the path was edited by hand where " + edited +
         " was already placed, and a path can be moved until a check point fits. Survey another point and place it now.");
  std::string early;  // check points that rebuilding did not test
  std::size_t earlyCount = 0;
  for (const auto& l : all) {
    if (!map.rebuilt || !l.check || !l.surveyed) continue;
    const auto marked = std::count_if(l.seen.begin(), l.seen.end(), [](const Sighting& s) { return s.beforeRebuild; });
    if (marked == 0) continue;
    if (std::size_t(marked) < l.seen.size()) {
      warn("Some of what " + safe(l.name) +
           " saw was marked before the points were rebuilt, so its error only partly tests them. To test the rebuilt points, "
           "remove it and place it again.");
      continue;
    }
    early += (early.empty() ? "" : ", ") + safe(l.name);
    ++earlyCount;
  }
  if (!early.empty())
    warn(early + (earlyCount == 1 ? " was" : " were") +
         " marked before the points were rebuilt. The error stays with the keyframe that saw it, so it tests the path, not the "
         "rebuilt points.");
  if (!notUsed.empty()) warn("Surveyed and placed, but the map has not been adjusted to: " + notUsed + ".");
  if (!map.origin)
    warn(
        "The map is not in survey coordinates, so its accuracy cannot be stated. Adjust it to control points or georeference it first.");
  else if (check.points > 0) {
    if (independent)
      out += "<p>At 95% confidence, from the check points (NSSDA): <b>" + number(horizontal95(check).value) + m +
             " horizontal</b>" + (check.heights > 0 ? " and <b>" + number(1.96 * check.height) + m + " vertical</b>" : "") +
             ".</p>\n";
    if (independent && horizontal95(check).uneven)
      warn(
          "The errors in easting and northing differ much: the RMSE of one is less than 0.6 of the other, for which NSSDA gives no "
          "factor. The horizontal figure is 1.96 times both together, the most that it can be for normally distributed errors.");
    if (check.points < 20)
      warn("NSSDA asks for at least 20 check points and ASPRS for 30; this survey has " + std::to_string(check.points) +
           ", so treat the figures as an indication.");
    Accuracy meters = check;
    meters.horizontal *= unit.meters, meters.height *= unit.meters;
    // No error can be more than three times the RMSE of nine points or fewer, as it is part of that. So also those that are
    // far beyond the others.
    std::string blunders;
    const auto far = [&](double error, double rmse, std::size_t n) {
      return farBeyond(error * unit.meters, rmse * unit.meters, n);
    };
    for (const auto& l : all) {
      if (!isSurveyed(l, true)) continue;
      const Vector3d off = *surveyOffset(map, l);
      if (far(off.head<2>().norm(), check.horizontal, check.points) ||
          (l.hasHeight && far(std::abs(off.z()), check.height, check.heights)))
        blunders += (blunders.empty() ? "" : ", ") + safe(l.name);
    }
    if (!blunders.empty())
      warn("Off by more than three times the RMSE, or six times that of the other check points: " + blunders +
           ". The ASPRS standard asks to find out why before stating an accuracy: look at the survey of the point, at its name, "
           "and at where it was placed in the map.");
    if (independent && blunders.empty()) out += asprsStatements(meters, details.surveyHorizontal, details.surveyHeight, unit);
    const auto off = [&](double mean, double rmse, std::size_t n) { return leans(mean * unit.meters, rmse * unit.meters, n); };
    if (off(check.mean.x(), check.x, check.horizontals) || off(check.mean.y(), check.y, check.horizontals) ||
        off(check.mean.z(), check.height, check.heights))
      warn("The check points are off in the same direction, on average ΔE " + difference(check.mean.x()) + ", ΔN " +
           difference(check.mean.y()) + (check.heights > 0 ? ", ΔH " + difference(check.mean.z()) : "") + m +
           ". Find the cause of this systematic error, such as another height system or a wrong antenna offset.");
  } else if (control.points > 0 && (fitted || whole || history.localized))
    warn(
        "No independent check points. The map was fitted to the control points, so their small errors do not show how accurate it is elsewhere.");
  else if (control.points == 0)
    warn("No surveyed points are placed in the map, so its accuracy was not measured.");

  out += "<h2>Landmarks used to place and correct the map</h2>\n";
  const std::string movedOnto = wholeMoveTable(map, unit), used = usedTable(map, unit);
  out += !used.empty()        ? used
         : !movedOnto.empty() ? ""
         : history.corrected  ? "<p>None. The path was corrected to a reference trajectory.</p>\n"
         : map.origin && map.epsg != 0
             ? "<p>None. GPS placed the map; its errors are under “Compared with GPS” if the recording was given.</p>\n"
             : "<p>None.</p>\n";
  out += movedOnto;

  if (map.origin && fitted) out += methodSection(inMeters);

  out += "<h2>Plan</h2>\n" + plan(map, unit);
  out += shiftSection(map, unit);

  out += "<h2>Trajectory</h2>\n";
  const Vector3d a = low + origin, b = high + origin;
  out += facts({{"Start", timeText(path[0])},
                {"End", timeText(path.back())},
                {"Duration", format("%.1f s", duration)},
                {"Length", number(length, 1) + m},
                {"Mean speed", duration > 0 ? format("%.2f", length / duration) + m + "/s" : ""},
                {"Positions (keyframes)", std::to_string(path.size())},
                {"Map points", map.cloud ? std::to_string(map.cloud->size()) : ""},
                {"Points from", map.rebuilt ? rebuiltText(*map.rebuilt, unit) : ""},
                {"Extent, easting", number(a.x()) + " to " + number(b.x())},
                {"Extent, northing", number(a.y()) + " to " + number(b.y())},
                {"Extent, height", number(a.z()) + " to " + number(b.z())},
                {"Distance from start to end", number((path.back().position - path[0].position).norm(), 2) + m},
                {"Largest correction by Adjust", map.unadjusted.empty() ? "" : number(moved) + m}});
  {
    Line height{"Height", {}};
    for (std::size_t k = 0; k < path.size(); ++k) height.points.emplace_back(traveled[k], path[k].position.z() + origin.z());
    out += "<h3>Height</h3>\n" + graph({height}, "Height along the path", unit);
  }
  if (map.accuracy.size() == path.size()) {
    std::vector<double> flat, up;
    std::vector<Line> lines{{"± horizontal", {}}, {"± height", {}}};
    const bool heights =
        std::any_of(map.accuracy.begin(), map.accuracy.end(), [](const PathAccuracy& p) { return p.position.z() > 0; });
    for (std::size_t k = 0; k < path.size(); ++k) {
      flat.push_back(map.accuracy[k].position.head<2>().norm() / unit.meters),
          up.push_back(map.accuracy[k].position.z() / unit.meters);
      lines[0].points.emplace_back(traveled[k], flat[k]), lines[1].points.emplace_back(traveled[k], up[k]);
    }
    const Spread h = spreadOf(flat), v = spreadOf(up);
    Rows typical{{"Horizontal", number(h.median), number(h.largest)}};
    if (heights)
      typical.push_back({"Height", number(v.median), number(v.largest)});
    else
      lines.pop_back();
    out += "<h3>Estimated accuracy</h3>\n" +
           table({"One standard deviation, in " + std::string(unit.name), "Typical", "Largest"}, typical) +
           graph(lines, "Estimated accuracy along the path", unit) +
           "<p class=note>What the adjustment expects from the accuracy of its input. It is an estimate, not a measurement: "
           "only check points or an independent reference show the real accuracy." +
           (heights ? "" : " Nothing measured heights.") + "</p>\n";
  }
  if (details.comparison)
    out += comparisonSection(*details.comparison, details.reference, details.referenceSystem, traveled, unit);
  out += "<h3>Misclosure</h3>\n" + misclosureTable(map.misclosure, unit);
  out += "<p>" + (map.slam ? describe(*map.slam) : std::string("SLAM warnings: not recorded for this map")) + "</p>\n";
  if (details.gps) {
    GpsFit g = *details.gps;
    for (double* v :
         {&g.horizontalMedian, &g.horizontalRmse, &g.horizontal95, &g.horizontalMax, &g.verticalMedian, &g.verticalRmse})
      *v /= unit.meters;
    out += "<h3>Compared with GPS</h3>\n" +
           table({unit.meters == 1 ? "Meters" : "US survey feet", "Median", "RMSE", "95%", "Largest"},
                 {{"Horizontal", number(g.horizontalMedian, 2), number(g.horizontalRmse, 2), number(g.horizontal95, 2),
                   number(g.horizontalMax, 2)},
                  {"Height", number(g.verticalMedian, 2), number(g.verticalRmse, 2), "", ""}}) +
           "<p class=note>" + std::to_string(g.compared) + " positions compared. " +
           (g.fitted ? "The path was first turned and shifted to fit GPS, so this compares its shape only. " : "") +
           "The difference includes the errors of GPS itself, and is not an independent check if GPS placed the map.</p>\n";
  }

  if (control.points + check.points > 0 ||
      std::any_of(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return l.surveyed && !l.seen.empty(); })) {
    const std::string note = std::string("<p class=note>Δ is map minus survey, in ") + unit.name +
                             ". Seen: how many times the point was placed in the map.</p>\n";
    if (map.origin) {
      if (control.points > 0) out += "<h2>Control points</h2>\n" + pointTable(map, false) + note;
      if (check.points > 0) out += "<h2>Check points</h2>\n" + pointTable(map, true) + note;
    }
  }
  out += pointErrorSection(pointErrors(inMeters), map.history, unit);
  Rows ties, unplaced;
  for (const auto& l : map.landmarks) {
    if (l.seen.empty()) unplaced.push_back({safe(l.name)});
    if (l.seen.size() < 2) continue;
    ties.push_back({safe(l.name), std::to_string(l.seen.size()), number(spreadOf(map, l))});
  }
  if (!ties.empty())
    out += "<h2>Landmarks seen more than once</h2>\n" +
           table({"Point", "Seen", "Furthest apart (" + std::string(unit.label) + ")"}, ties) +
           "<p class=note>How well the map agrees with itself where the path returned.</p>\n";

  std::vector<std::string> remarks;
  if (details.doubt)
    remarks.push_back("Check " + safe(details.doubt->name) + ": the other points put it " +
                      number(details.doubt->distance / unit.meters, 2) + m + " from its surveyed position, where about " +
                      number(details.doubt->expected / unit.meters, 2) + m + " is normal.");
  for (const auto& advice : coverageAdvice(inMeters)) remarks.push_back(safe(advice.text));
  for (const auto& f : checkPath(inMeters))
    remarks.push_back("Path positions " + std::to_string(f.first) + " to " + std::to_string(f.last) + ": " + safe(f.text));
  if (!unplaced.empty()) {
    std::string names;
    for (const auto& u : unplaced) names += (names.empty() ? "" : ", ") + u[0];
    remarks.push_back("Surveyed but not placed in the map, so not used: " + names + ".");
  }
  if (!remarks.empty()) {
    out += "<h2>Remarks</h2>\n<ul>\n";
    for (const auto& r : remarks) out += "<li>" + r + "</li>\n";
    out += "</ul>\n";
  }

  constexpr std::size_t kMostRows = 50;
  Rows rows;
  const std::size_t count = std::min(kMostRows, path.size());
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t k = i * (path.size() - 1) / (count - 1);
    const Vector3d p = path[k].position + origin;
    const Vector3d turn = path[k].rollPitchYaw * 180 / M_PI;
    rows.push_back({std::to_string(k), format("%.3f", double(nanoseconds(path[k]) - nanoseconds(path[0])) * 1e-9),
                    number(traveled[k], 1), number(p.x()), number(p.y()), number(p.z()), number(turn.x(), 2), number(turn.y(), 2),
                    number(turn.z(), 2)});
  }
  out += "<h2>Path positions</h2>\n" +
         table({"No.", "Time (s)", "Distance (" + std::string(unit.label) + ")", "Easting", "Northing", "Height", "Roll (°)",
                "Pitch (°)", "Yaw (°)"},
               rows) +
         "<p class=note>" +
         (count < path.size() ? std::to_string(count) + " of " + std::to_string(path.size()) +
                                    " positions, evenly spread. The trajectory export has all of them. "
                              : "") +
         "Time is from the start. Yaw is counter-clockwise from east.</p>\n";
  out += "<h2>Signed</h2>\n<table class=sign><tr><td>Name</td><td>Date</td><td>Signature</td></tr></table>\n";
  return out + "<p class=note>Written by lio-sam-offline.</p>\n</body></html>\n";
}

void writeReport(const Map& map, const ReportDetails& details, const std::string& path) {
  writeFile(path, surveyReport(map, details));
}

}  // namespace lio_sam_offline
