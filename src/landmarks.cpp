#include "lio_sam_offline/landmarks.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <stdexcept>

#include "lio_sam_offline/map_io.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

constexpr const char* kHeader = "name,x,y,z,survey_x,survey_y,survey_z,error,keyframe,local_x,local_y,local_z,use,adjusted";
constexpr std::size_t kColumns = 14;  // older files lack the last one or two

double number(const std::string& text) {
  std::size_t used = 0;
  double value = NAN;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception&) {
  }
  if (used != text.size() || !std::isfinite(value)) throw std::runtime_error("'" + text + "' is not a number");
  return value;
}

Eigen::Vector3d numbers(const std::vector<std::string>& cells, std::size_t first) {
  return {number(cells.at(first)), number(cells.at(first + 1)), number(cells.at(first + 2))};
}

// Reads x,y,z where z may be missing.
void readSurveyed(const std::vector<std::string>& cells, std::size_t first, Landmark& l) {
  l.hasHeight = cells.size() > first + 2 && !cells[first + 2].empty();
  l.surveyed = {number(cells.at(first)), number(cells.at(first + 1)), l.hasHeight ? number(cells[first + 2]) : 0};
}

void readUse(const std::string& use, Landmark& l) {
  if (use == "vertical" && l.surveyed && !l.hasHeight) throw std::runtime_error("'vertical' needs a height");
  if (!use.empty() && use != "control" && use != "horizontal" && use != "vertical" && use != "check")
    throw std::runtime_error("'" + use + "' is not 'control', 'horizontal', 'vertical' or 'check'");
  setCorrections(l, use != "vertical" && use != "check", use != "horizontal" && use != "check");
}

// One surveyed point: name,x,y,z or name,x,y or name,x,y,z,use
void readPoint(const std::vector<std::string>& cells, std::vector<Landmark>& out) {
  if (cells.size() < 3 || cells.size() > 5) throw std::runtime_error("expected name,x,y,z or name,x,y");
  for (const auto& l : out)
    if (l.name == cells[0]) throw std::runtime_error("'" + cells[0] + "' appears twice");
  Landmark l{cells[0], {}, {}};
  readSurveyed(cells, 1, l);
  if (cells.size() == 5) readUse(cells[4], l);
  out.push_back(l);
}

// One line from writeLandmarks()
void readSighting(const std::vector<std::string>& cells, std::vector<Landmark>& out) {
  if (cells.size() > kColumns || cells.size() < kColumns - 2)
    throw std::runtime_error("expected " + std::to_string(kColumns) + " columns");
  auto l = std::find_if(out.begin(), out.end(), [&](const Landmark& o) { return o.name == cells[0]; });
  if (l == out.end()) l = out.insert(l, {cells[0], {}, {}});
  if (!cells[4].empty()) readSurveyed(cells, 4, *l);
  if (cells.size() >= kColumns - 1) readUse(cells[12], *l);
  // Older files do not say, so take it that Adjust was the last step.
  l->used = cells.size() == kColumns ? cells[13] == "yes" : !l->check;
  if (cells[8].empty()) return;
  const double keyframe = number(cells[8]);
  if (keyframe < 0 || keyframe != std::floor(keyframe)) throw std::runtime_error("bad keyframe number");
  l->seen.push_back({static_cast<std::size_t>(keyframe), numbers(cells, 9)});
}

}  // namespace

bool correctsHorizontal(const Landmark& l) { return l.surveyed && !l.check && l.horizontal; }
bool correctsHeight(const Landmark& l) { return l.surveyed && !l.check && l.hasHeight && l.vertical; }

void setCorrections(Landmark& l, bool horizontal, bool height) {
  height = height && (l.hasHeight || !l.surveyed);
  l.check = !horizontal && !height;
  if (l.check) horizontal = height = true;  // all of its error counts
  if (!l.hasHeight) height = true;          // for when one is entered
  if (l.horizontal != horizontal || l.vertical != height) l.used = false;
  l.horizontal = horizontal, l.vertical = height;
}

const char* useOf(const Landmark& l) {
  if (l.check) return "check";
  if (!l.horizontal) return "vertical";
  return l.vertical ? "control" : "horizontal";
}

Sighting sightingOf(const Map& map, std::size_t point) {
  if (map.sizes.empty())
    throw std::runtime_error("this map does not record which scan each point came from; process the bag again to use landmarks");
  std::size_t left = point;
  for (const auto count : {&KeyframeSize::corners, &KeyframeSize::surfaces})
    for (std::size_t k = 0; k < map.sizes.size(); ++k) {
      if (left < map.sizes[k].*count)
        return {k, map.trajectory.at(k).transform().inverse() * (*map.cloud)[point].getVector3fMap().cast<double>()};
      left -= map.sizes[k].*count;
    }
  throw std::runtime_error("no such map point");
}

Eigen::Vector3d positionOf(const Map& map, const Sighting& s) { return map.trajectory.at(s.keyframe).transform() * s.local; }

std::optional<Eigen::Vector3d> surveyOffset(const Map& map, const Landmark& l) {
  if (!map.origin || !l.surveyed || l.seen.empty()) return std::nullopt;
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& s : l.seen) mean += positionOf(map, s) / double(l.seen.size());
  Eigen::Vector3d off = mean + *map.origin - *l.surveyed;
  if (!l.hasHeight) off.z() = 0;
  return off;
}

std::optional<double> surveyError(const Map& map, const Landmark& l) {
  const auto off = surveyOffset(map, l);
  if (!off) return std::nullopt;
  return std::hypot(l.horizontal ? off->head<2>().norm() : 0, l.vertical ? off->z() : 0);
}

Influence influenceOf(const Map& map, const Landmark& l) {
  const auto in = [&](const std::vector<ShapingPoint>& points) {
    return std::any_of(points.begin(), points.end(), [&](const ShapingPoint& p) {  // also under another name
      return p.name == l.name || (p.surveyed && l.surveyed && (*p.surveyed - *l.surveyed).head<2>().norm() < 0.002);
    });
  };
  const auto& h = map.history;
  const bool last = l.used || in(h.lastAdjust);
  if (in(h.landmarks) || (last && map.unadjusted.empty())) return Influence::ForGood;
  return last                                                        ? Influence::LastAdjust
         : in(h.placedBy) || in(h.levelledBy) || in(h.localizedFrom) ? Influence::Placed
         : in(h.editedAt)                                            ? Influence::Edited
                                                                     : Influence::None;
}

bool heldByWholeMove(const Map& map, const Landmark& l) {
  if (!map.history.movedWhole || !l.surveyed || l.check) return false;
  const auto in = [&](const std::vector<ShapingPoint>& points, bool height) {
    return std::any_of(points.begin(), points.end(), [&](const ShapingPoint& p) {
      if (p.name != l.name || !p.surveyed || (height && !p.hasHeight)) return false;
      const Eigen::Vector3d off = *p.surveyed - *l.surveyed;
      return (height ? std::abs(off.z()) : off.head<2>().norm()) < 1e-3;
    });
  };
  const auto& h = map.history;
  return (!correctsHorizontal(l) || in(h.placedBy, false)) &&
         (!correctsHeight(l) || in(h.placedBy, true) || in(h.levelledBy, true));
}

void checkLandmarkName(const std::string& name) {
  if (name.find_first_not_of(" \t") == std::string::npos) throw std::runtime_error("a landmark needs a name");
  if (name.find_first_of(",\"\r\n") != std::string::npos)
    throw std::runtime_error("landmark names cannot contain commas, quotes or line breaks");
}

std::vector<Landmark> readLandmarks(const std::string& path, double metres) {
  std::vector<Landmark> out;
  bool ours = false;
  readLines(path, [&](std::size_t lineNumber, const std::string& line) {
    const auto cells = splitCells(line);
    if (lineNumber == 1) {
      ours = line == kHeader || line + ",adjusted" == kHeader || line + ",use,adjusted" == kHeader;
      std::string first = cells[0];
      std::transform(first.begin(), first.end(), first.begin(), [](unsigned char c) { return std::tolower(c); });
      if (first == "name") {
        // The second column is x: a file with northing first would be read the wrong way round, and two points still fit.
        std::string second = cells.size() > 1 ? cells[1] : "";
        std::transform(second.begin(), second.end(), second.begin(), [](unsigned char c) { return char(std::tolower(c)); });
        if (!ours && (second.find("north") != std::string::npos || second == "y"))
          throw std::runtime_error(path + ": its columns must be name, easting (x), northing (y), height");
        return;
      }
    }
    checkLandmarkName(cells[0]);
    ours ? readSighting(cells, out) : readPoint(cells, out);
  });
  if (out.empty() && !ours) throw std::runtime_error(path + ": no landmarks found");
  for (auto& l : out) {
    if (l.surveyed) *l.surveyed *= metres;
    for (auto& s : l.seen) s.local *= metres;
  }
  return out;
}

void writeLandmarks(const Map& map, const std::string& path, double metres) {
  const Eigen::Vector3d origin = map.origin.value_or(Eigen::Vector3d::Zero());
  std::string text = std::string(kHeader) + "\n";
  const auto row = [&](const Landmark& l, const Sighting* s) {
    checkLandmarkName(l.name);
    text += l.name;
    if (s) {
      const Eigen::Vector3d p = (positionOf(map, *s) + origin) / metres;
      text += format(",%.4f,%.4f,%.4f", p.x(), p.y(), p.z());
    } else {
      text += ",,,";
    }
    text += l.surveyed ? format(",%.4f,%.4f,", l.surveyed->x() / metres, l.surveyed->y() / metres) : ",,,";
    if (l.surveyed && l.hasHeight) text += format("%.4f", l.surveyed->z() / metres);
    const auto error = surveyError(map, l);
    text += error ? format(",%.4f", *error / metres) : ",";
    text += s ? "," + std::to_string(s->keyframe) +
                    format(",%.4f,%.4f,%.4f", s->local.x() / metres, s->local.y() / metres, s->local.z() / metres)
              : ",,,,";
    text += "," + std::string(useOf(l)) + (l.used ? ",yes\n" : ",no\n");
  };
  for (const auto& l : map.landmarks) {
    if (l.seen.empty()) row(l, nullptr);
    for (const auto& s : l.seen) row(l, &s);
  }
  writeFile(path, text);
}

void addSurveyed(std::vector<Landmark>& landmarks, const std::vector<Landmark>& from) {
  for (const auto& f : from) {
    if (!f.surveyed) continue;
    const auto l = std::find_if(landmarks.begin(), landmarks.end(), [&](const Landmark& o) { return o.name == f.name; });
    if (l == landmarks.end())
      landmarks.push_back({f.name, {}, f.surveyed, f.hasHeight, f.check, false, f.horizontal, f.vertical});
    else {
      const bool same = l->surveyed && (*l->surveyed - *f.surveyed).norm() < 1e-3 && l->hasHeight == f.hasHeight &&
                        l->horizontal == f.horizontal && l->vertical == f.vertical;
      l->used = l->used && same;
      l->surveyed = f.surveyed, l->hasHeight = f.hasHeight, l->check = f.check;
      l->horizontal = f.horizontal, l->vertical = f.vertical;
    }
  }
}

std::vector<Landmark> carryLandmarks(const Map& from, const Map& to) {
  constexpr double kReach = 0.5;  // seconds beyond either end of the path
  const auto& path = to.trajectory;
  std::vector<Landmark> out;
  bool any = false;
  for (Landmark l : from.landmarks) {
    std::vector<Sighting> seen;
    for (const auto& s : l.seen) {
      const double t = from.trajectory.at(s.keyframe).time;
      if (path.empty() || t < path.front().time - kReach || t > path.back().time + kReach) continue;
      const auto next =
          std::lower_bound(path.begin(), path.end(), t, [](const TrajectoryPoint& p, double at) { return p.time < at; });
      const std::size_t b = std::min(std::size_t(next - path.begin()), path.size() - 1), a = b == 0 ? 0 : b - 1;
      // Where the sensor was at that moment, between two of the new positions.
      const double span = path[b].time - path[a].time, part = span > 0 ? std::clamp((t - path[a].time) / span, 0.0, 1.0) : 0;
      const Eigen::Isometry3d before = path[a].transform(), after = path[b].transform();
      Eigen::Isometry3d at = Eigen::Isometry3d::Identity();
      at.linear() = Eigen::Quaterniond(before.linear()).slerp(part, Eigen::Quaterniond(after.linear())).toRotationMatrix();
      at.translation() = before.translation() + part * (after.translation() - before.translation());
      const std::size_t k = part < 0.5 ? a : b;
      seen.push_back({k, path[k].transform().inverse() * at * s.local, to.rebuilt.has_value()});
      any = true;
    }
    l.seen = std::move(seen);
    l.used = false;
    out.push_back(std::move(l));
  }
  if (!any) out.clear();
  return out;
}

}  // namespace lio_sam_offline
