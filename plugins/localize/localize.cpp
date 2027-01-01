#include "localize.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

#include "../../src/text_file.hpp"
#include "coordinates.hpp"
#include "lio_sam_offline/adjustment.hpp"  // trust, kFarEndNoticeable
#include "lio_sam_offline/landmarks.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Matrix2d, Eigen::Matrix3d, Eigen::Vector2d, Eigen::Vector3d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kApart = 1;            // meters: points nearer than this are one place
constexpr double kDistanceOff = 0.005;  // meters between the two distances that are worth a warning
constexpr double kOddScale = 1000e-6;   // from 1
constexpr double kOtherFrame = 100;     // meters that a control point moves: then the targets are in other coordinates
constexpr double kMoved = 1;            // meters that one moves that are worth a word about points without a target
constexpr double kPoorFit = 0.05;       // meters of RMS that are worth a warning
constexpr double kNoFit = 1;            // meters of RMS: nothing is written

// How many places there are, points within kApart of one another counting once.
std::size_t places(const std::vector<Vector2d>& points) {
  std::vector<Vector2d> found;
  for (const auto& p : points)
    if (std::none_of(found.begin(), found.end(), [&](const Vector2d& o) { return (p - o).norm() <= kApart; })) found.push_back(p);
  return found.size();
}

std::string lengthText(double meters, const LengthUnit& unit) { return format("%.3f %s", meters / unit.meters, unit.label); }

// The same turn and scale, seen in the sensor's axes at a keyframe turned by `rotation`. Scaling x and y alike commutes with
// turning about the vertical, so this holds before and after the turn.
Matrix3d stretchAt(const Matrix3d& rotation, double scale) {
  return rotation.transpose() * Vector3d(scale, scale, 1).asDiagonal() * rotation;
}

}  // namespace

Vector3d LocalizeSolution::apply(const Vector3d& full) const {
  const Vector2d at = to + scale * (Eigen::Rotation2Dd(turn) * (full.head<2>() - from));
  return {at.x(), at.y(), full.z() + rise};
}

Vector2d LocalizeSolution::translation() const { return to - scale * (Eigen::Rotation2Dd(turn) * from); }

LocalizeSolution solveLocalization(const std::vector<LocalizePoint>& points, bool scale, const LengthUnit& unit) {
  LocalizeSolution out;
  out.scaled = scale;
  std::vector<const LocalizePoint*> flat, up;
  std::string names;
  for (const auto& p : points) {
    if (!p.source.allFinite() || !p.target.allFinite()) throw std::runtime_error("'" + p.name + "' has no usable coordinates");
    if (p.check) continue;
    if (p.horizontal) flat.push_back(&p), names += (names.empty() ? "" : ", ") + p.name;
    if (p.height) up.push_back(&p);
  }
  const std::size_t fewest = scale ? 3 : 2;
  const std::string needs = std::string(scale ? "localizing with a scale" : "localizing") + " takes at least " +
                            std::to_string(fewest) + " control points that correct horizontally (H)";
  if (flat.size() < fewest)
    throw std::runtime_error(needs + "; there are " + std::to_string(flat.size()) + (names.empty() ? "" : ": " + names));
  std::vector<Vector2d> sources, targets;
  for (const auto* p : flat) sources.push_back(p->source.head<2>()), targets.push_back(p->target.head<2>());
  if (const std::size_t n = std::min(places(sources), places(targets)); n < fewest)
    throw std::runtime_error(needs + ", more than " + lengthText(kApart, unit) + " apart in the map and in their coordinates; " +
                             "these are at " + std::to_string(n) + (n == 1 ? " place" : " places"));

  // About the middles, from the first point, so that millimeters survive coordinates of millions of meters.
  const Vector2d sourceBase = sources[0], targetBase = targets[0];
  Vector2d sourceMiddle = Vector2d::Zero(), targetMiddle = Vector2d::Zero();
  for (std::size_t i = 0; i < flat.size(); ++i)
    sourceMiddle += (sources[i] - sourceBase) / double(flat.size()),
        targetMiddle += (targets[i] - targetBase) / double(flat.size());
  double along = 0, across = 0, squares = 0, targetSquares = 0;
  for (std::size_t i = 0; i < flat.size(); ++i) {
    const Vector2d a = sources[i] - sourceBase - sourceMiddle, b = targets[i] - targetBase - targetMiddle;
    along += a.dot(b);
    across += a.x() * b.y() - a.y() * b.x();
    squares += a.squaredNorm(), targetSquares += b.squaredNorm();
  }
  const double fit = std::hypot(along, across);
  if (!(fit > 1e-6 * std::sqrt(squares * targetSquares)))
    throw std::runtime_error(
        "no turn fits these points better than any other: is one of them mirrored, or their names mixed up, or easting and "
        "northing swapped?");
  out.turn = std::atan2(across, along);
  if (scale) out.scale = fit / squares;
  out.from = sourceBase + sourceMiddle, out.to = targetBase + targetMiddle;
  for (const auto* p : up) out.rise += (p->target.z() - p->source.z()) / double(up.size());
  out.horizontals = flat.size(), out.heights = up.size();

  double flatSquares = 0, upSquares = 0;
  for (const bool check : {false, true})
    for (const auto& p : points) {
      if (p.check != check) continue;
      const Vector3d off = out.apply(p.source) - p.target;
      LocalizeResidual r{p.name, 0, 0, 0, p.horizontal, p.height, check};
      if (r.horizontal) r.east = off.x(), r.north = off.y();
      if (r.height) r.up = off.z();
      if (!check) flatSquares += r.east * r.east + r.north * r.north, upSquares += r.up * r.up;
      out.residuals.push_back(r);
    }
  out.rmsHorizontal = std::sqrt(flatSquares / double(flat.size()));
  if (!up.empty()) out.rmsHeight = std::sqrt(upSquares / double(up.size()));
  if (out.rmsHorizontal > kNoFit || out.rmsHeight > kNoFit)
    throw std::runtime_error("the points do not fit: left over, RMS, are " + lengthText(out.rmsHorizontal, unit) +
                             " horizontally and " + lengthText(out.rmsHeight, unit) +
                             " in height. Check the units, the coordinate system, the names and the columns of the points");
  if (out.rmsHorizontal > kPoorFit)
    out.notes.push_back("the control points fit poorly: " + lengthText(out.rmsHorizontal, unit) + " horizontally, RMS");
  if (out.rmsHeight > kPoorFit)
    out.notes.push_back("the control points fit poorly: " + lengthText(out.rmsHeight, unit) + " in height, RMS");
  for (const auto& r : out.residuals)
    if (r.check && (std::hypot(r.east, r.north) > 2 * kPoorFit || std::abs(r.up) > 2 * kPoorFit))
      out.notes.push_back("check point " + r.name + " is off by " + lengthText(std::hypot(r.east, r.north), unit) +
                          " horizontally and " + lengthText(std::abs(r.up), unit) + " in height");
  if (!scale && flat.size() > 2 && std::abs(fit / squares - 1) > kOddScale)
    out.notes.push_back(
        format("a scale of %+.0f ppm would fit the points better than none: check the units and the coordinate "
               "system, or ask for the scale",
               (fit / squares - 1) * 1e6));

  if (flat.size() == fewest)
    out.notes.push_back(std::to_string(fewest) +
                        " points are the fewest that this takes, so small residuals prove nothing: add a point, or check points");
  if (up.empty()) out.notes.push_back("no point constrains height, so heights were not changed");
  if (up.size() == 1) out.notes.push_back("the height comes from one point alone, which nothing checks");
  if (!scale && flat.size() == 2) {
    const double was = (sources[1] - sources[0]).norm(), is = (targets[1] - targets[0]).norm();
    if (std::abs(is - was) > kDistanceOff)
      out.notes.push_back("the two points are " + lengthText(was, unit) + " apart in the map and " + lengthText(is, unit) +
                          " in their coordinates, " + lengthText(std::abs(is - was), unit) +
                          format(" (%.0f ppm) different: that is what is left, half at each", std::abs(is / was - 1) * 1e6));
  }
  if (std::abs(out.scale - 1) > kOddScale)
    out.notes.push_back(
        format("the scale is %+.0f ppm from 1, which is more than grid and ground differ by: check the units, the "
               "coordinate system and the points",
               (out.scale - 1) * 1e6));
  return out;
}

LocalizePlan planLocalization(const Map& map, const std::vector<Landmark>& targets, const LocalizeOptions& options) {
  if (map.las) throw std::runtime_error("a LAS or LAZ file is only looked at here: localize it with the localize-las command");
  if (!map.cloud || map.cloud->empty()) throw std::runtime_error("there is no map to localize");
  if (map.history.localized && !options.again)
    throw std::runtime_error(
        "this map has already been localized. To do it again on top of that, say so: --again yes, or tick 'Localize it again'");
  if (options.epsg != 0) crsName(options.epsg);  // throws if unknown

  LocalizePlan plan;
  plan.landmarks = map.landmarks;
  addSurveyed(plan.landmarks, targets);
  const Vector3d origin = map.origin.value_or(Vector3d::Zero());
  std::vector<LocalizePoint> points;
  std::vector<std::string> leftOut;
  for (const auto& target : targets) {
    if (!target.surveyed) continue;
    plan.targets.push_back(target.name);
    const Landmark& l =
        *std::find_if(plan.landmarks.begin(), plan.landmarks.end(), [&](const Landmark& o) { return o.name == target.name; });
    LocalizePoint p{l.name, {}, *l.surveyed, l.check || correctsHorizontal(l), l.check ? l.hasHeight : correctsHeight(l),
                    l.check};
    const auto typed = std::find_if(options.sources.begin(), options.sources.end(),
                                    [&](const Landmark& s) { return s.name == l.name && s.surveyed; });
    if (typed != options.sources.end()) {
      p.source = *typed->surveyed;
      p.height = p.height && typed->hasHeight;
    } else if (!l.seen.empty()) {
      p.source = origin;
      for (const auto& s : l.seen) p.source += positionOf(map, s) / double(l.seen.size());
    } else {
      leftOut.push_back(l.name + " is not placed in the map, so it was left out");
      continue;
    }
    if (p.horizontal || p.height) points.push_back(p);
  }
  const LengthUnit unit = unitOf(map.units, options.epsg ? options.epsg : map.epsg);
  plan.solution = solveLocalization(points, options.scale, unit);
  auto& s = plan.solution;
  auto& notes = s.notes;
  notes.insert(notes.end(), leftOut.begin(), leftOut.end());

  // How far the end of the path moves if one of the points is off: large for points close together.
  double squares = 0, farthest = 0, moved = 0;
  for (const auto& p : points) {
    if (p.check || !p.horizontal) continue;
    squares += (p.source.head<2>() - s.from).squaredNorm();
    moved = std::max(moved, (s.apply(p.source) - p.source).head<2>().norm());
  }
  for (const auto& p : map.trajectory) farthest = std::max(farthest, ((p.position + origin).head<2>() - s.from).norm());
  if (const double farEnd = trust::kSightingMeters * farthest / std::sqrt(squares); farEnd > kFarEndNoticeable)
    notes.push_back("the points are close together for a map this large: " + lengthText(trust::kSightingMeters, unit) +
                    " at one of them means " + lengthText(farEnd, unit) + " at the far end");

  // Named as the map's own system, the targets are in it, however far they are.
  const bool same = options.epsg != 0 && options.epsg == map.epsg;
  plan.newFrame =
      map.origin && !same && (moved > kOtherFrame || (options.epsg != 0 && map.epsg != 0 && options.epsg != map.epsg));
  plan.epsg = options.epsg ? options.epsg : plan.newFrame ? 0 : map.epsg;
  plan.units = map.units;
  // Without its system, a map in US survey feet would change to meters on screen.
  if (plan.epsg == 0 && map.units == Units::System && unitOf(Units::System, map.epsg).meters != 1)
    plan.units = Units::UsSurveyFeet;
  if (map.epsg != 0 && plan.epsg == 0)
    notes.push_back("the targets are in other coordinates than the map, so EPSG:" + std::to_string(map.epsg) +
                    " no longer names its system; name the new one if it has a name");
  if (s.scaled && plan.epsg != 0 && std::abs(s.scale - 1) > 1e-6)
    notes.push_back("distances are now scaled, so they may no longer be those of the grid of EPSG:" + std::to_string(plan.epsg));
  if (plan.newFrame)
    for (const auto& l : plan.landmarks)
      if (l.surveyed && std::find(plan.targets.begin(), plan.targets.end(), l.name) == plan.targets.end())
        plan.dropped.push_back(l.name);
  if (map.origin && !plan.newFrame && moved > kMoved) {
    std::string names;
    for (const auto& l : plan.landmarks)
      if (l.surveyed && std::find(plan.targets.begin(), plan.targets.end(), l.name) == plan.targets.end())
        names += (names.empty() ? "" : ", ") + l.name;
    if (!names.empty())
      notes.push_back("the map moves by " + lengthText(moved, unit) +
                      ", and the surveyed coordinates of points without a target were not changed: " + names);
  }
  // A system is for one part of the Earth.
  if (plan.epsg != 0)
    for (const auto& system : coordinateSystems()) {
      if (system.epsg != plan.epsg) continue;
      const auto at = fromGrid({Vector3d(s.to.x(), s.to.y(), 0)}, plan.epsg).front();
      if (!system.covers(at.x(), at.y()))
        notes.push_back("the targets lie outside the area that EPSG:" + std::to_string(plan.epsg) +
                        " is for: are easting and northing the right way round?");
    }
  if (!plan.dropped.empty()) {
    std::string names;
    for (const auto& n : plan.dropped) names += (names.empty() ? "" : ", ") + n;
    notes.push_back("surveyed coordinates that are in the old system, and have none in the new, are left out of the new map: " +
                    names);
  }
  return plan;
}

Map applyLocalization(const Map& map, const LocalizePlan& plan) {
  const LocalizeSolution& s = plan.solution;
  Map out = map;
  out.landmarks = plan.landmarks;
  const auto listed = [](const std::vector<std::string>& names, const std::string& name) {
    return std::find(names.begin(), names.end(), name) != names.end();
  };
  for (auto& l : out.landmarks)
    if (listed(plan.dropped, l.name)) l.surveyed.reset(), l.used = false;

  const Vector3d was = map.origin.value_or(Vector3d::Zero());
  const double height = map.trajectory.empty() ? double(map.cloud->front().z) : map.trajectory.front().position.z();
  const Vector3d origin = chooseOrigin({s.to.x(), s.to.y(), was.z() + height + s.rise});
  // In the maps' own coordinates, so that the large numbers cancel before anything is rounded.
  const Vector2d from = s.from - was.head<2>(), to = s.to - origin.head<2>();
  const double up = was.z() + s.rise - origin.z();
  const Matrix2d turn = s.scale * Eigen::Rotation2Dd(s.turn).toRotationMatrix();
  const auto move = [&](const Vector3d& p) {
    const Vector2d at = to + turn * (p.head<2>() - from);
    return Vector3d(at.x(), at.y(), p.z() + up);
  };

  // What is stored relative to a keyframe takes the scale with it; the turn and shift come with the keyframe.
  if (s.scale != 1) {
    std::vector<Matrix3d> stretch;
    for (const auto& p : map.trajectory) stretch.push_back(stretchAt(p.transform().linear(), s.scale));
    for (auto& l : out.landmarks)
      for (auto& seen : l.seen) seen.local = stretch.at(seen.keyframe) * seen.local;
    for (auto& scan : out.scans) scan.pose.translation() = stretch.at(scan.after) * scan.pose.translation();
  }
  for (auto* path : {&out.trajectory, &out.unadjusted})
    for (auto& p : *path) {
      p.position = move(p.position);
      p.rollPitchYaw.z() = std::remainder(p.rollPitchYaw.z() + s.turn, 2 * kPi);
    }
  out.cloud.reset(new MapCloud(*map.cloud));
#pragma omp parallel for
  for (std::ptrdiff_t i = 0; i < std::ptrdiff_t(out.cloud->size()); ++i) {  // signed for MSVC's OpenMP 2.0
    auto& p = (*out.cloud)[std::size_t(i)];
    p.getVector3fMap() = move(p.getVector3fMap().cast<double>()).cast<float>();
  }
  out.origin = origin;
  out.epsg = plan.epsg;
  out.units = plan.units;
  out.accuracy.clear();  // that was of where it was before

  // The targets now place the map.
  auto& h = out.history;
  const auto target = [&](const std::string& name) -> const Landmark* {
    for (const auto& l : plan.landmarks)
      if (l.name == name && listed(plan.targets, name)) return &l;
    return nullptr;
  };
  // What had shaped or placed the map, and what localizes it, stays on record for good, where it was and where it is now.
  const auto remember = [&](const std::string& name, const std::optional<Vector3d>& surveyed, bool hasHeight) {
    const bool known = std::any_of(h.localizedFrom.begin(), h.localizedFrom.end(), [&](const ShapingPoint& p) {
      return p.name == name && p.surveyed.has_value() == surveyed.has_value() &&
             (!surveyed || (*p.surveyed - *surveyed).norm() < 0.001);
    });
    if (!known) h.localizedFrom.push_back({name, surveyed, hasHeight});
  };
  std::vector<ShapingPoint> shaping = h.localizedFrom;
  for (auto* points : {&h.placedBy, &h.leveledBy, &h.landmarks, &h.lastAdjust, &h.editedAt})
    shaping.insert(shaping.end(), points->begin(), points->end());
  for (const auto& l : map.landmarks)
    if (l.used && !l.check) shaping.push_back({l.name, l.surveyed, l.surveyed && l.hasHeight});
  for (const auto& p : shaping) {
    remember(p.name, p.surveyed, p.hasHeight);
    if (p.surveyed) remember(p.name, s.apply(*p.surveyed), p.hasHeight);
    if (const Landmark* t = target(p.name)) remember(p.name, t->surveyed, t->hasHeight);
  }
  for (const auto& r : s.residuals)
    if (const Landmark* t = r.check ? nullptr : target(r.name)) remember(t->name, t->surveyed, t->hasHeight);
  if (plan.newFrame)  // what Adjust starts from is now in the new coordinates
    for (auto* points : {&h.placedBy, &h.leveledBy, &h.landmarks, &h.lastAdjust, &h.editedAt})
      for (auto& p : *points) {
        if (const Landmark* t = target(p.name))
          p.surveyed = t->surveyed, p.hasHeight = p.hasHeight && t->hasHeight;
        else if (p.surveyed)
          p.surveyed = s.apply(*p.surveyed);
      }
  std::vector<ShapingPoint> heightsBefore = h.leveledBy;
  if (heightsBefore.empty())
    std::copy_if(h.placedBy.begin(), h.placedBy.end(), std::back_inserter(heightsBefore),
                 [](const ShapingPoint& p) { return p.hasHeight; });
  h.leveledBy = s.heights > 0 ? std::vector<ShapingPoint>{} : heightsBefore;
  h.placedBy.clear();
  for (const auto& r : s.residuals) {
    const Landmark* t = r.check ? nullptr : target(r.name);
    if (!t) continue;
    (r.horizontal ? h.placedBy : h.leveledBy).push_back({t->name, t->surveyed, r.height});
  }
  h.placed = h.movedWhole = false;
  if (h.localized)
    ++h.localized->times, h.localized->turn = std::remainder(h.localized->turn + s.turn, 2 * kPi), h.localized->scale *= s.scale;
  else
    h.localized = LocalizeRecord{1, s.turn, s.scale};
  return out;
}

std::string describeLocalization(const LocalizePlan& plan, const LengthUnit& unit) {
  const LocalizeSolution& s = plan.solution;
  const auto n = [&](double meters) { return meters / unit.meters; };
  std::string out = format("turned %+.6f degrees, counterclockwise seen from above\n", s.turn * 180 / kPi);
  out += s.scaled ? format("scale %.8f (%+.1f ppm), horizontal only\n", s.scale, (s.scale - 1) * 1e6)
                  : std::string("scale: not changed\n");
  out += format("shift at the middle of the control points: east %+.3f, north %+.3f %s\n", n(s.to.x() - s.from.x()),
                n(s.to.y() - s.from.y()), unit.label);
  out += s.heights > 0 ? format("height: %+.3f %s, the mean of %zu points\n", n(s.rise), unit.label, s.heights)
                       : std::string("height: not changed\n");
  const Vector2d t = s.translation();
  out += format("target = scale x R(turn) x source + (%.4f, %.4f) %s\n", n(t.x()), n(t.y()), unit.label);
  out += format("residuals, map minus target, in %s:\n%-16s %-12s %9s %9s %9s\n", unit.name, "point", "use", "dN", "dE", "dH");
  // Nothing left is written as 0.000, never -0.000.
  const auto part = [&](bool there, double meters) {
    return there ? format("%.3f", std::abs(n(meters)) < 0.0005 ? 0.0 : n(meters)) : std::string("-");
  };
  double flat = 0, up = 0;
  std::size_t flats = 0, ups = 0;
  for (const auto& r : s.residuals) {
    const char* use = r.check ? "check" : !r.horizontal ? "height only" : !r.height ? "2D" : "3D";
    out += format("%-16s %-12s %9s %9s %9s\n", r.name.c_str(), use, part(r.horizontal, r.north).c_str(),
                  part(r.horizontal, r.east).c_str(), part(r.height, r.up).c_str());
    if (!r.check) continue;
    if (r.horizontal) flat += r.east * r.east + r.north * r.north, ++flats;
    if (r.height) up += r.up * r.up, ++ups;
  }
  out += "RMS of the control points: horizontal " + lengthText(s.rmsHorizontal, unit) +
         (s.heights > 0 ? ", height " + lengthText(s.rmsHeight, unit) : "") + "\n";
  if (flats + ups > 0)
    out += "RMS of the check points, which took no part:" +
           (flats > 0 ? " horizontal " + lengthText(std::sqrt(flat / double(flats)), unit) : "") +
           (ups > 0 ? std::string(flats > 0 ? "," : "") + " height " + lengthText(std::sqrt(up / double(ups)), unit) : "") + "\n";
  for (const auto& note : s.notes) out += "note: " + note + "\n";
  return out;
}

}  // namespace lio_sam_offline
