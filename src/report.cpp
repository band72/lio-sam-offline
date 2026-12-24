#include "lio_sam_offline/report.hpp"

#include <algorithm>
#include <cmath>

#include "lio_sam_offline/coordinates.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

std::string safe(const std::string& text) {
  std::string out;
  for (const char c : text) switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      case '\n': out += "<br>"; break;
      default: out += c;
    }
  return out;
}
std::string metres(double v, int digits = 3) { return format("%.*f", digits, v); }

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
std::string facts(const std::vector<std::pair<std::string, std::string>>& items) {
  std::string out = "<table class=facts>\n";
  for (const auto& [name, value] : items)
    if (!value.empty()) out += "<tr><th>" + name + "</th><td>" + value + "</td></tr>\n";
  return out + "</table>\n";
}

std::int64_t nanoseconds(const TrajectoryPoint& p) { return p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9); }

std::string timeText(const TrajectoryPoint& p) {
  const std::int64_t ns = nanoseconds(p);
  std::string out = format("%lld.%09lld s", static_cast<long long>(ns / 1000000000), static_cast<long long>(ns % 1000000000));
  const std::time_t seconds = ns / 1000000000;
  if (seconds > 946684800) {  // from 2000 on; earlier means the clock was never set
    std::tm t{};
    gmtime_r(&seconds, &t);
    char text[40];
    std::strftime(text, sizeof text, "%Y-%m-%d %H:%M:%S UTC", &t);
    out = std::string(text) + " (" + out + ")";
  }
  return (p.timeNs != 0 ? "" : "≈ ") + out;
}

bool isSurveyed(const Landmark& l, bool check) { return l.surveyed && !l.seen.empty() && l.check == check; }

std::string pointTable(const Map& map, bool check) {
  Rows rows;
  for (const auto& l : map.landmarks) {
    if (!isSurveyed(l, check)) continue;
    const Vector3d off = *surveyOffset(map, l), &at = *l.surveyed;
    rows.push_back({safe(l.name), metres(at.x()), metres(at.y()), l.hasHeight ? metres(at.z()) : "–", difference(off.x()),
                    difference(off.y()), l.hasHeight ? difference(off.z()) : "–", metres(off.head<2>().norm()),
                    std::to_string(l.seen.size())});
  }
  return table({"Point", "Easting", "Northing", "Height", "ΔE", "ΔN", "ΔH", "Horizontal", "Seen"}, rows);
}

std::string accuracyTable(const Accuracy& control, const Accuracy& check) {
  Rows rows;
  const auto add = [&](const char* name, const Accuracy& a) {
    if (a.points == 0) return;
    rows.push_back(
        {name, std::to_string(a.points), metres(a.x), metres(a.y), metres(a.horizontal), a.heights ? metres(a.height) : "–"});
  };
  add("Control points (used in Adjust)", control);
  add("Check points (independent)", check);
  if (rows.empty()) return "";
  return table({"RMSE in metres", "Points", "Easting", "Northing", "Horizontal", "Height"}, rows);
}

// The plan, north up.
std::string plan(const Map& map) {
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
    marks.push_back({&l, at, off ? Vector2d(off->head<2>()) : Vector2d(0, 0)});
    worst = std::max(worst, marks.back().off.norm());
  }
  Vector2d low = path[0], high = low;
  for (const auto& p : path) low = low.cwiseMin(p), high = high.cwiseMax(p);
  for (const auto& m : marks) low = low.cwiseMin(m.at), high = high.cwiseMax(m.at);
  const Vector2d size = (high - low).cwiseMax(1);
  const double scale = std::min((kWidth - 2 * kMargin) / size.x(), 620 / size.y());  // pixels per metre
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
  double bar = std::pow(10, std::floor(std::log10(size.maxCoeff() / 3)));
  for (const double step : {5.0, 2.0})
    if (bar * step <= size.maxCoeff() / 3) {
      bar *= step;
      break;
    }
  const double y = height - 14;
  out += format("<path class=bar d='M10 %.1fv8h%.1fv-8'/><text x=%.1f y=%.1f>%g m</text>\n", y - 8, bar * scale, 16 + bar * scale,
                y, bar);
  out += "<path class=bar d='M700 40v-30m-5 9l5-9l5 9'/><text x=695 y=54>N</text>\n</svg>\n";
  std::string caption = "<p class=note>Green dot: start. Red square: end. ";
  if (std::any_of(marks.begin(), marks.end(), [](const Mark& m) { return m.landmark->surveyed.has_value(); }))
    caption += "Triangle: control point. Circle: check point. ";
  if (enlarge > 0) caption += format("Red lines run from the map to the surveyed position, enlarged %g times. ", enlarge);
  if (!map.origin) caption += "The map is not in survey coordinates, so up is not north. ";
  return caption + "</p>\n" + out;
}

const char* const kStyle = R"(
body{font:14px/1.45 system-ui,'Noto Sans',sans-serif;color:#1b1f23;max-width:800px;margin:24px auto;padding:0 16px}
h1{font-size:24px;margin:0 0 4px}h2{font-size:17px;margin:28px 0 8px;border-bottom:1px solid #aab;padding-bottom:3px}
table{border-collapse:collapse;width:100%;margin:8px 0;font-variant-numeric:tabular-nums}
th,td{border-bottom:1px solid #dde;padding:3px 6px;text-align:right;overflow-wrap:anywhere}
th:first-child,td:first-child,.facts td{text-align:left}thead{display:table-header-group}tr{break-inside:avoid}
.facts th{width:32%;font-weight:600}.note{color:#555;font-size:12.5px}.warn{border-left:4px solid #c77700;padding:4px 10px;margin:8px 0}
svg{width:100%;margin-top:4px;border:1px solid #ccd;break-inside:avoid}svg text{font-size:12px;paint-order:stroke;stroke:#fff;stroke-width:3px}
.path{fill:none;stroke:#2563a8;stroke-width:1.6}.start{fill:#1a8f3c}.end{fill:#c62828}.control{fill:#fff;stroke:#111;stroke-width:1.5}
.check{fill:#fff;stroke:#111;stroke-width:1.5}.other{fill:#777}.error{stroke:#c62828;stroke-width:1.5}.bar{fill:none;stroke:#111;stroke-width:1.5}
.sign td{height:44px;vertical-align:bottom;border-bottom:1px solid #333;width:33%}.sign{border-spacing:20px 0;border-collapse:separate}
@page{margin:16mm}@media print{body{margin:0;max-width:none;font-size:11px}h2{break-after:avoid}}
)";

}  // namespace

Accuracy accuracy(const Map& map, bool checkPoints) {
  Accuracy out;
  Vector3d sum = Vector3d::Zero();
  for (const auto& l : map.landmarks) {
    if (!isSurveyed(l, checkPoints)) continue;
    const auto off = surveyOffset(map, l);
    if (!off) continue;
    sum += off->cwiseAbs2();
    ++out.points;
    out.heights += l.hasHeight;
  }
  if (out.points == 0) return out;
  out.x = std::sqrt(sum.x() / double(out.points)), out.y = std::sqrt(sum.y() / double(out.points));
  out.horizontal = std::hypot(out.x, out.y);
  if (out.heights > 0) out.height = std::sqrt(sum.z() / double(out.heights));
  return out;
}

std::string surveyReport(const Map& map, const ReportDetails& details) {
  if (map.trajectory.size() < 2) throw std::runtime_error("this map has no path to report on; process the bag again");
  const auto& path = map.trajectory;
  const Vector3d origin = map.origin.value_or(Vector3d::Zero());
  const Accuracy control = accuracy(map, false), check = accuracy(map, true);

  std::vector<double> travelled{0};
  Vector3d low = path[0].position, high = low;
  for (std::size_t k = 1; k < path.size(); ++k) {
    travelled.push_back(travelled.back() + (path[k].position - path[k - 1].position).norm());
    low = low.cwiseMin(path[k].position), high = high.cwiseMax(path[k].position);
  }
  const double length = travelled.back(), duration = double(nanoseconds(path.back()) - nanoseconds(path[0])) * 1e-9;
  double moved = 0;
  for (std::size_t k = 0; k < map.unadjusted.size(); ++k)
    moved = std::max(moved, (map.unadjusted[k].position - path[k].position).norm());
  const std::string system = map.epsg != 0 ? safe(crsName(map.epsg)) + " (EPSG:" + std::to_string(map.epsg) + ")"
                             : map.origin  ? "That of the control points; its name was not given"
                                           : "None: metres from where the recording started";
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
                {"Heights", map.epsg != 0 && control.points == 0 ? "Above the WGS 84 ellipsoid, not sea level"
                            : control.heights > 0 && map.origin  ? "Those of the control points"
                                                                 : ""},
                {"Method",
                 std::string("Lidar and IMU mapping (LIO-SAM)") + (map.unadjusted.empty() ? "" : ", then adjusted to landmarks")},
                {"Notes", safe(details.notes)}});

  out += "<h2>Accuracy</h2>\n" + accuracyTable(map.origin ? control : Accuracy{}, map.origin ? check : Accuracy{});
  const auto warn = [&](const std::string& text) { out += "<p class=warn>" + text + "</p>\n"; };
  if (!map.origin)
    warn(
        "The map is not in survey coordinates, so its accuracy cannot be stated. Adjust it to control points or georeference it first.");
  else if (check.points > 0) {
    out += "<p>At 95% confidence, from the check points (NSSDA): <b>" + metres(1.7308 * check.horizontal) + " m horizontal</b>" +
           (check.heights > 0 ? " and <b>" + metres(1.96 * check.height) + " m vertical</b>" : "") + ".</p>\n";
    if (check.points < 20)
      warn("The standard asks for at least 20 check points; this survey has " + std::to_string(check.points) +
           ", so treat the figure as an indication.");
  } else if (control.points > 0 && !map.unadjusted.empty())
    warn(
        "No independent check points. The map was fitted to the control points, so their small errors do not show how accurate it is elsewhere.");
  else if (control.points == 0)
    warn("No surveyed points are placed in the map, so its accuracy was not measured.");

  out += "<h2>Plan</h2>\n" + plan(map);

  out += "<h2>Trajectory</h2>\n";
  const Vector3d a = low + origin, b = high + origin;
  out += facts({{"Start", timeText(path[0])},
                {"End", timeText(path.back())},
                {"Duration", format("%.1f s", duration)},
                {"Length", metres(length, 1) + " m"},
                {"Mean speed", duration > 0 ? format("%.2f m/s", length / duration) : ""},
                {"Positions (keyframes)", std::to_string(path.size())},
                {"Map points", map.cloud ? std::to_string(map.cloud->size()) : ""},
                {"Extent, easting", metres(a.x()) + " to " + metres(b.x())},
                {"Extent, northing", metres(a.y()) + " to " + metres(b.y())},
                {"Extent, height", metres(a.z()) + " to " + metres(b.z())},
                {"Distance from start to end", metres((path.back().position - path[0].position).norm(), 2) + " m"},
                {"Largest correction by Adjust", map.unadjusted.empty() ? "" : metres(moved) + " m"}});
  if (details.gps) {
    const GpsFit& g = *details.gps;
    out += "<h3>Compared with GPS</h3>\n" +
           table({"Metres", "Median", "RMSE", "95%", "Largest"},
                 {{"Horizontal", metres(g.horizontalMedian, 2), metres(g.horizontalRmse, 2), metres(g.horizontal95, 2),
                   metres(g.horizontalMax, 2)},
                  {"Height", metres(g.verticalMedian, 2), metres(g.verticalRmse, 2), "", ""}}) +
           "<p class=note>" + std::to_string(g.compared) + " positions compared. " +
           (g.fitted ? "The path was first turned and shifted to fit GPS, so this compares its shape only. " : "") +
           "The difference includes the errors of GPS itself, and is not an independent check if GPS placed the map.</p>\n";
  }

  if (control.points + check.points > 0 ||
      std::any_of(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return l.surveyed && !l.seen.empty(); })) {
    const char* note =
        "<p class=note>Δ is map minus survey, in metres. Seen: how many times the point was placed in the map.</p>\n";
    if (map.origin) {
      if (control.points > 0) out += "<h2>Control points</h2>\n" + pointTable(map, false) + note;
      if (check.points > 0) out += "<h2>Check points</h2>\n" + pointTable(map, true) + note;
    }
  }
  Rows ties, unplaced;
  for (const auto& l : map.landmarks) {
    if (l.seen.empty()) unplaced.push_back({safe(l.name)});
    if (l.seen.size() < 2) continue;
    double apart = 0;
    for (const auto& p : l.seen)
      for (const auto& q : l.seen) apart = std::max(apart, (positionOf(map, p) - positionOf(map, q)).norm());
    ties.push_back({safe(l.name), std::to_string(l.seen.size()), metres(apart)});
  }
  if (!ties.empty())
    out += "<h2>Landmarks seen more than once</h2>\n" + table({"Point", "Seen", "Furthest apart (m)"}, ties) +
           "<p class=note>How well the map agrees with itself where the path returned.</p>\n";

  std::vector<std::string> remarks;
  if (details.doubt)
    remarks.push_back("Check " + safe(details.doubt->name) + ": the other points put it " + metres(details.doubt->distance, 2) +
                      " m from its surveyed position, where about " + metres(details.doubt->expected, 2) + " m is normal.");
  for (const auto& advice : coverageAdvice(map)) remarks.push_back(safe(advice.text));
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
                    metres(travelled[k], 1), metres(p.x()), metres(p.y()), metres(p.z()), metres(turn.x(), 2),
                    metres(turn.y(), 2), metres(turn.z(), 2)});
  }
  out += "<h2>Path positions</h2>\n" +
         table({"No.", "Time (s)", "Distance (m)", "Easting", "Northing", "Height", "Roll (°)", "Pitch (°)", "Yaw (°)"}, rows) +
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
