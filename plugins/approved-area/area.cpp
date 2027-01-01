#include "area.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <set>
#include <stdexcept>

#include "measure.hpp"

namespace lio_sam_offline {
namespace {

constexpr std::size_t kInside = 20;  // check points that a pass needs

Measurement asArea(const Outline& outline) { return {MeasureKind::Area, outline, true}; }

std::string bare(std::string line) {
  if (line.rfind("\xEF\xBB\xBF", 0) == 0) line.erase(0, 3);
  line.erase(std::remove_if(line.begin(), line.end(), [](unsigned char c) { return std::isspace(c); }), line.end());
  std::transform(line.begin(), line.end(), line.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return line;
}

double number(const std::string& text) {
  std::size_t used = 0;
  double value = 0;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception&) {
    used = 0;
  }
  if (used == 0 || used != text.size() || !std::isfinite(value)) throw std::runtime_error("\"" + text + "\" is not a number");
  return value;
}

}  // namespace

std::string outlineFault(const Outline& outline) {
  if (outline.size() < 3) return "it has fewer than 3 corners";
  if (crossesItself(asArea(outline))) return "its sides cross";
  if (sizeOf(outline) <= 0) return "it has no size";
  return "";
}

Outline readOutline(const std::string& path, double meters) {
  std::ifstream in(path);
  std::string line;
  if (!in || !std::getline(in, line)) throw std::runtime_error("it cannot be read");
  if (bare(line) != "x,y") throw std::runtime_error("its first line must be x,y");
  Outline out;
  while (std::getline(in, line)) {
    line = bare(line);
    if (line.empty()) continue;
    const auto comma = line.find(',');
    if (comma == std::string::npos) throw std::runtime_error("a line does not hold x,y: " + line);
    out.emplace_back(number(line.substr(0, comma)) * meters, number(line.substr(comma + 1)) * meters);
  }
  if (out.size() > 1 && (out.front() - out.back()).norm() < 0.001) out.pop_back();  // closed by repeating the first
  if (const std::string fault = outlineFault(out); !fault.empty()) throw std::runtime_error(fault);
  return out;
}

std::string outlineCsv(const Outline& outline, double meters) {
  std::string out = "x,y\n";
  for (const auto& c : outline) {
    char line[80];
    std::snprintf(line, sizeof line, "%.3f,%.3f\n", c.x() / meters, c.y() / meters);
    out += line;
  }
  return out;
}

bool insideOutline(const Outline& outline, const Eigen::Vector2d& place) {
  bool in = false;
  for (std::size_t i = 0, k = outline.size() - 1; i < outline.size(); k = i++) {
    const Eigen::Vector2d a = outline[i] - place, b = outline[k] - place, side = b - a;
    const double along = side.squaredNorm() > 0 ? std::clamp(-a.dot(side) / side.squaredNorm(), 0.0, 1.0) : 0;
    if ((a + along * side).norm() < 0.001) return true;
    if ((a.y() > 0) != (b.y() > 0) && a.x() + (b.x() - a.x()) * -a.y() / (b.y() - a.y()) > 0) in = !in;
  }
  return in;
}

double sizeOf(const Outline& outline) { return areaOf(asArea(outline)); }

namespace {

void block(Verification& result, std::string what, std::string where, std::string advice) {
  if (result.verdict != Verdict::Misses) result.verdict = Verdict::NotVerified;
  result.deficiencies.push_back({std::move(what), std::move(where), std::move(advice)});
}

double toSides(const Outline& outline, const Eigen::Vector2d& place) {
  double least = 1e300;
  for (std::size_t i = 0, k = outline.size() - 1; i < outline.size(); k = i++) {
    const Eigen::Vector2d a = outline[i] - place, side = outline[k] - outline[i];
    const double along = side.squaredNorm() > 0 ? std::clamp(-a.dot(side) / side.squaredNorm(), 0.0, 1.0) : 0;
    least = std::min(least, (a + along * side).norm());
  }
  return least;
}

// Whether a place is within the outline stretched like a band around its corners.
bool withinHull(Outline corners, const Eigen::Vector2d& place) {
  std::sort(corners.begin(), corners.end(),
            [](const auto& a, const auto& b) { return a.x() != b.x() ? a.x() < b.x() : a.y() < b.y(); });
  Outline hull;
  const auto turnsRight = [](const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& c) {
    return (b - a).x() * (c - a).y() - (b - a).y() * (c - a).x() <= 0;
  };
  for (int pass = 0; pass < 2; ++pass) {
    const std::size_t start = hull.size();
    for (const auto& c : corners) {
      while (hull.size() >= start + 2 && turnsRight(hull[hull.size() - 2], hull.back(), c)) hull.pop_back();
      hull.push_back(c);
    }
    hull.pop_back();
    std::reverse(corners.begin(), corners.end());
  }
  return hull.size() >= 3 && insideOutline(hull, place);
}

constexpr double kCarved = 3;  // meters from a side: a point this near, yet outside, within the outline's span

}  // namespace

void judgeArea(Verification& result, const Criteria& criteria) {
  const Outline& outline = criteria.area;
  std::size_t counted = 0, flats = 0, heights = 0;
  Eigen::Vector2d low = Eigen::Vector2d::Constant(1e300), high = -low, from = low, to = high;
  for (const auto& c : outline) from = from.cwiseMin(c), to = to.cwiseMax(c);
  std::string carved;
  for (const auto& p : result.points) {
    if (!p.check) continue;
    if (p.counted) {
      ++counted, flats += p.hasFlat, heights += p.hasHeight;
      low = low.cwiseMin(p.at), high = high.cwiseMax(p.at);
    }
    if (!p.outside || !p.offset) continue;
    // Far beyond a target: twice the RMSE, which few points of a good map exceed.
    const bool bad = (criteria.targetH > 0 && p.hasFlat && p.offset->head<2>().norm() > 2 * criteria.targetH) ||
                     (criteria.targetV > 0 && p.hasHeight && std::abs(p.offset->z()) > 2 * criteria.targetV);
    if (bad && toSides(outline, p.at) < kCarved && withinHull(outline, p.at)) carved += (carved.empty() ? "" : ", ") + p.name;
  }
  if (counted < kInside)
    block(result, "Only " + std::to_string(counted) + " check points inside the approved area; a pass needs at least 20.", "",
          "Survey more check points inside the outline, or widen it to where they are.");
  else if (criteria.targetV > 0 && heights < kInside)
    block(result, "Only " + std::to_string(heights) + " check points with a height inside the approved area; a pass needs 20.",
          "", "Survey the heights of more check points inside the outline.");
  else if (criteria.targetH > 0 && !result.heightOnly && flats < kInside)
    block(result,
          "Only " + std::to_string(flats) + " check points measured in x and y inside the approved area; a pass needs 20.", "",
          "Survey more check points on corners and poles inside the outline.");
  const Eigen::Vector2d covered = high - low, whole = to - from;
  if (counted > 0 && (covered.x() < whole.x() / 3 || covered.y() < whole.y() / 3))
    block(result, "The check points are all in one part of the approved area, so they say nothing of the rest of it.", "",
          "Spread the check points over the whole area within the outline, or draw it around where they are.");
  if (!carved.empty())
    block(result, "The outline is cut around check points that miss the target.", carved,
          "Draw the outline around the area of interest, not around the errors, or correct the map there.");
}

double scannedShare(const std::vector<Eigen::Vector2d>& points, const Outline& outline) {
  Eigen::Vector2d low = outline.front(), high = low;
  for (const auto& c : outline) low = low.cwiseMin(c), high = high.cwiseMax(c);
  const double square = std::max(2.0, (high - low).maxCoeff() / 100);
  std::set<std::pair<long, long>> filled;
  for (const auto& p : points)
    if ((p.array() >= low.array()).all() && (p.array() <= high.array()).all())
      filled.insert({long((p.x() - low.x()) / square), long((p.y() - low.y()) / square)});
  std::size_t squares = 0, reached = 0;
  for (long i = 0; i <= long((high.x() - low.x()) / square); ++i)
    for (long k = 0; k <= long((high.y() - low.y()) / square); ++k) {
      if (!insideOutline(outline, low + square * Eigen::Vector2d(double(i) + 0.5, double(k) + 0.5))) continue;
      ++squares, reached += filled.count({i, k});
    }
  return squares > 0 ? double(reached) / double(squares) : 1;  // thinner than a square: the other rules decide
}

void judgeScanned(Verification& result, double share) {
  if (share >= 2.0 / 3) return;
  block(result,
        "Of the approved area, the scan reaches " + std::to_string(int(std::lround(100 * share))) + "%; a pass needs two thirds.",
        "", "Draw the outline around what was scanned, or scan the rest.");
}

LeftOut leftOut(const std::vector<PointResult>& points) {
  LeftOut out;
  for (const auto& p : points) {
    if (!p.check || !p.outside) continue;
    ++out.points;
    if (p.offset) {
      const double flat = p.hasFlat ? p.offset->head<2>().norm() : 0, up = p.hasHeight ? std::abs(p.offset->z()) : 0;
      out.worst = std::max({out.worst, flat, up});
    }
  }
  return out;
}

std::vector<Eigen::Vector2d> siteOf(const std::vector<Eigen::Vector2d>& points) {
  if (points.empty()) return {};
  Eigen::Vector2d low = points.front(), high = low;
  for (const auto& p : points) low = low.cwiseMin(p), high = high.cwiseMax(p);
  const double square = std::max(1.0, (high - low).maxCoeff() / 200);
  std::set<std::pair<long, long>> filled;
  for (const auto& p : points) filled.insert({long((p.x() - low.x()) / square), long((p.y() - low.y()) / square)});
  std::vector<Eigen::Vector2d> out;
  for (const auto& [i, k] : filled) out.push_back(low + square * Eigen::Vector2d(double(i) + 0.5, double(k) + 0.5));
  return out;
}

double shareInside(const std::vector<Eigen::Vector2d>& site, const Outline& outline) {
  if (site.empty()) return 0;
  const auto in = std::count_if(site.begin(), site.end(), [&](const auto& p) { return insideOutline(outline, p); });
  return double(in) / double(site.size());
}

std::string planSvg(const std::vector<Eigen::Vector2d>& site, const Outline& outline, const std::vector<PointResult>& points) {
  Eigen::Vector2d low = outline.front(), high = low;
  const auto take = [&](const Eigen::Vector2d& p) { low = low.cwiseMin(p), high = high.cwiseMax(p); };
  for (const auto& p : outline) take(p);
  for (const auto& p : site) take(p);
  for (const auto& p : points) take(p.at);
  const double scale = 600 / std::max((high - low).maxCoeff(), 1.0), edge = 10;
  const auto place = [&](const Eigen::Vector2d& p) {
    return std::pair{edge + scale * (p.x() - low.x()), edge + scale * (high.y() - p.y())};
  };
  const auto print = [](const char* format, auto... values) {
    char text[200];
    std::snprintf(text, sizeof text, format, values...);
    return std::string(text);
  };
  std::string out = print("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.0f\" height=\"%.0f\">\n",
                          scale * (high.x() - low.x()) + 2 * edge, scale * (high.y() - low.y()) + 2 * edge);
  for (const auto& p : site) {
    const auto [x, y] = place(p);
    out += print("<rect x=\"%.1f\" y=\"%.1f\" width=\"3\" height=\"3\" fill=\"#ccc\"/>", x - 1.5, y - 1.5);
  }
  out +=
      "\n<polygon fill=\"none\" stroke=\"#c00\" stroke-width=\"4\" stroke-linecap=\"round\" stroke-dasharray=\"1 8\" points=\"";
  for (const auto& p : outline) {
    const auto [x, y] = place(p);
    out += print("%.1f,%.1f ", x, y);
  }
  out += "\"/>\n";
  for (const auto& p : points) {
    if (!p.check) continue;
    const auto [x, y] = place(p.at);
    out += print("<circle cx=\"%.1f\" cy=\"%.1f\" r=\"4\" stroke=\"#111\" fill=\"%s\"/>", x, y, p.outside ? "none" : "#111");
  }
  return out + "\n</svg>\n";
}

}  // namespace lio_sam_offline
