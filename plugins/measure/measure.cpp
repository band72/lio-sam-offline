#include "measure.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace lio_sam_offline {
namespace {

double cross(const Eigen::Vector2d& a, const Eigen::Vector2d& b) { return a.x() * b.y() - a.y() * b.x(); }

std::string number(double value, int decimals) {
  char text[64];
  std::snprintf(text, sizeof text, "%.*f", decimals, value);
  return text;
}

const char* nameOf(MeasureKind kind) {
  return kind == MeasureKind::Distance ? "distance" : kind == MeasureKind::Path ? "path" : "area";
}

}  // namespace

double lengthOf(const Measurement& m) {
  if (m.height.empty()) return horizontalOf(m);
  double length = 0;
  for (std::size_t i = 1; i < m.at.size(); ++i)
    length += std::hypot((m.at[i] - m.at[i - 1]).norm(), m.height[i] - m.height[i - 1]);
  return length;
}

double horizontalOf(const Measurement& m) {
  double length = 0;
  for (std::size_t i = 1; i < m.at.size(); ++i) length += (m.at[i] - m.at[i - 1]).norm();
  if (m.kind == MeasureKind::Area && m.at.size() > 2) length += (m.at.front() - m.at.back()).norm();
  return length;
}

double riseOf(const Measurement& m) { return m.height.empty() ? 0 : m.height.back() - m.height.front(); }

double areaOf(const Measurement& m) {
  if (m.kind != MeasureKind::Area || m.at.size() < 3) return 0;
  double twice = 0;
  // From the first corner, because products of full coordinates would lose the small digits.
  for (std::size_t i = 2; i < m.at.size(); ++i) twice += cross(m.at[i - 1] - m.at[0], m.at[i] - m.at[0]);
  return std::abs(twice) / 2;
}

bool crossesItself(const Measurement& m) {
  const std::size_t n = m.at.size();
  if (m.kind != MeasureKind::Area || n < 4) return false;
  const auto side = [](const Eigen::Vector2d& a, const Eigen::Vector2d& b, const Eigen::Vector2d& p) {
    return cross(b - a, p - a);
  };
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t j = i + 2; j < n; ++j) {
      if (i == 0 && j == n - 1) continue;  // neighbours
      const auto &a = m.at[i], &b = m.at[i + 1], &c = m.at[j], &d = m.at[(j + 1) % n];
      if (side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0) return true;
    }
  return false;
}

double azimuth(const Eigen::Vector2d& from, const Eigen::Vector2d& to) {
  const Eigen::Vector2d way = to - from;
  const double degrees = std::atan2(way.x(), way.y()) * 180 / M_PI;
  return degrees < 0 ? degrees + 360 : degrees;
}

std::string lengthText(double metres, const LengthUnit& unit) { return number(metres / unit.metres, 2) + " " + unit.label; }

std::string areaText(double squareMetres, const LengthUnit& unit) {
  const double area = squareMetres / (unit.metres * unit.metres);
  std::string text = number(area, 2) + " " + unit.label + "²";
  constexpr double kHectare = 10000, kAcre = 43560;
  if (unit.metres == 1 && area >= kHectare) text += " (" + number(area / kHectare, 3) + " ha)";
  if (unit.metres != 1 && area >= kAcre / 10) text += " (" + number(area / kAcre, 3) + " acres)";
  return text;
}

std::string measurementTable(const std::vector<Measurement>& all, const Eigen::Vector2d& origin, const LengthUnit& unit,
                             double originHeight) {
  const std::string u = unit.label;
  const bool solid = std::any_of(all.begin(), all.end(), [](const Measurement& m) { return !m.height.empty(); });
  std::string text = "number\tkind\tlength (" + u + ")\tarea (" + u + "²)\t";
  if (solid) text += "horizontal (" + u + ")\theight difference (" + u + ")\t";
  text += "coordinates (" + u + ")\n";
  for (std::size_t i = 0; i < all.size(); ++i) {
    const auto& m = all[i];
    const bool high = !m.height.empty();
    text +=
        std::to_string(i + 1) + "\t" + nameOf(m.kind) + (high ? " 3D" : "") + "\t" + number(lengthOf(m) / unit.metres, 3) + "\t";
    if (m.kind == MeasureKind::Area && !crossesItself(m)) text += number(areaOf(m) / (unit.metres * unit.metres), 3);
    if (solid) {
      text += "\t";
      if (high) text += number(horizontalOf(m) / unit.metres, 3);
      text += "\t";
      if (high) text += number(riseOf(m) / unit.metres, 3);
    }
    for (std::size_t k = 0; k < m.at.size(); ++k) {
      const Eigen::Vector2d full = (origin + m.at[k]) / unit.metres;
      text += (k ? "; " : "\t") + number(full.x(), 3) + ", " + number(full.y(), 3);
      if (high) text += ", " + number((originHeight + m.height[k]) / unit.metres, 3);
    }
    text += "\n";
  }
  return text;
}

}  // namespace lio_sam_offline
