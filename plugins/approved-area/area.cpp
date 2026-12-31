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

Outline readOutline(const std::string& path, double metres) {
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
    out.emplace_back(number(line.substr(0, comma)) * metres, number(line.substr(comma + 1)) * metres);
  }
  if (out.size() > 1 && (out.front() - out.back()).norm() < 0.001) out.pop_back();  // closed by repeating the first
  if (const std::string fault = outlineFault(out); !fault.empty()) throw std::runtime_error(fault);
  return out;
}

std::string outlineCsv(const Outline& outline, double metres) {
  std::string out = "x,y\n";
  for (const auto& c : outline) {
    char line[80];
    std::snprintf(line, sizeof line, "%.3f,%.3f\n", c.x() / metres, c.y() / metres);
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

void judgeArea(Verification& result, const Outline& outline) {
  std::size_t counted = 0;
  Eigen::Vector2d low = Eigen::Vector2d::Constant(1e300), high = -low, from = low, to = high;
  for (const auto& c : outline) from = from.cwiseMin(c), to = to.cwiseMax(c);
  for (const auto& p : result.points)
    if (p.counted && p.check) ++counted, low = low.cwiseMin(p.at), high = high.cwiseMax(p.at);
  const auto block = [&](std::string what, std::string advice) {
    if (result.verdict != Verdict::Misses) result.verdict = Verdict::NotVerified;
    result.deficiencies.push_back({std::move(what), "", std::move(advice)});
  };
  if (counted < kInside)
    block("Only " + std::to_string(counted) + " check points inside the approved area; a pass needs at least 20.",
          "Survey more check points inside the outline, or widen it to where they are.");
  const Eigen::Vector2d covered = high - low, whole = to - from;
  if (counted > 0 && covered.x() < whole.x() / 3 && covered.y() < whole.y() / 3)
    block("The check points are all in one part of the approved area, so they say nothing of the rest of it.",
          "Spread the check points over the whole area within the outline, or draw it around where they are.");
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
