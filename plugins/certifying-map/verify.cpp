#include "verify.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

#include "area.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include <Eigen/Dense>
#include <limits>
#include "snap_landmark.hpp"

namespace lio_sam_offline {
namespace {

// The ground at `at`, seen from above, as a sighting there, if the map shows open ground: points low down, and nothing
// rising from it within half a meter. A corner that was not found has walls there, and is not taken for ground.
std::optional<Sighting> openGround(const Map& map, const Eigen::Vector2d& at) {
  constexpr double kNear = 0.5, kSlope = 0.2, kRising = 1.2;  // meters
  std::vector<std::size_t> near;
  double low = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < map.cloud->size(); ++i) {
    const auto& p = (*map.cloud)[i];
    if (!((Eigen::Vector2d(p.x, p.y) - at).squaredNorm() <= kNear * kNear)) continue;
    near.push_back(i), low = std::min(low, double(p.z));
  }
  std::vector<Eigen::Vector3d> ground;
  std::size_t lowest = 0;
  for (const std::size_t i : near) {
    const auto& p = (*map.cloud)[i];
    // Something rises from here: a wall, a pole, a bush. A roof, a wire or a branch leaves a gap below it.
    if (p.z > low + kSlope && p.z < low + kRising) return std::nullopt;
    if (p.z <= low + kSlope) ground.emplace_back(p.x, p.y, p.z), lowest = i;
  }
  if (ground.size() < 5 || map.sizes.empty() || map.sizes.size() != map.trajectory.size()) return std::nullopt;
  // A plane through them, read at `at`: the ground may slope.
  Eigen::MatrixXd a(ground.size(), 3);
  Eigen::VectorXd z(ground.size());
  for (std::size_t i = 0; i < ground.size(); ++i)
    a.row(Eigen::Index(i)) << ground[i].x() - at.x(), ground[i].y() - at.y(), 1, z(Eigen::Index(i)) = ground[i].z();
  const Eigen::Vector3d target(at.x(), at.y(), a.colPivHouseholderQr().solve(z).z());
  // A sighting is a place relative to a keyframe: start from a point's, and move it to the target.
  Sighting seen = sightingOf(map, lowest);
  const Eigen::Vector3d from = positionOf(map, seen);
  Eigen::Matrix3d turn;
  for (int i = 0; i < 3; ++i) {
    Sighting moved = seen;
    moved.local += Eigen::Vector3d::Unit(i);
    turn.col(i) = positionOf(map, moved) - from;
  }
  seen.local += turn.transpose() * (target - from);
  return seen;
}

constexpr double kBeside = 0.5;     // meters: how far from its surveyed place an unmarked corner or pole may be
constexpr double kSame = 0.001;     // meters: coordinates that agree
constexpr std::size_t kFull = 30;   // check points that ASPRS asks for
constexpr std::size_t kFlat = 20;   // in a point cloud: corners and poles that NSSDA asks for, to judge x and y
constexpr std::size_t kPass = 20;   // check points that a pass needs, as NSSDA asks
constexpr double kSameMark = 0.05;  // meters: surveyed this close together, two points are one mark, whatever their names

// A measured length, with its unit: centimeters for a map in meters.
std::string measured(double meters, const LengthUnit& unit) {
  char text[32];
  if (unit.meters == 1)
    std::snprintf(text, sizeof text, "%.1f cm", 100 * meters);
  else
    std::snprintf(text, sizeof text, "%.3f %s", meters / unit.meters, unit.label);
  return text;
}

void append(std::string& list, const std::string& name) { list += (list.empty() ? "" : ", ") + name; }

std::string folded(std::string name) {
  std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return name;
}

bool near(const Eigen::Vector3d& a, bool aHeight, const Eigen::Vector3d& b, bool bHeight) {
  const Eigen::Vector3d off = a - b;
  return off.head<2>().norm() < kSameMark && (!aHeight || !bHeight || std::abs(off.z()) < kSameMark);
}

bool sameMark(const Landmark& a, const Landmark& b) {
  return a.surveyed && b.surveyed && near(*a.surveyed, a.hasHeight, *b.surveyed, b.hasHeight);
}

// Whether this mark shaped or placed the path, under its own name or another.
bool shapedThePath(const Map& map, const Landmark& l) {
  if (influenceOf(map, l) != Influence::None) return true;
  const auto in = [&](const std::vector<ShapingPoint>& points) {
    return std::any_of(points.begin(), points.end(), [&](const ShapingPoint& p) {
      return folded(p.name) == folded(l.name) || (p.surveyed && near(*p.surveyed, p.hasHeight, *l.surveyed, l.hasHeight));
    });
  };
  const auto& h = map.history;
  if (in(h.placedBy) || in(h.leveledBy) || in(h.landmarks) || in(h.lastAdjust) || in(h.editedAt) || in(h.localizedFrom))
    return true;
  return std::any_of(map.landmarks.begin(), map.landmarks.end(), [&](const Landmark& m) {
    return m.used && !m.check && (folded(m.name) == folded(l.name) || sameMark(m, l));
  });
}

bool differs(const Landmark& a, const Landmark& b) {
  const Eigen::Vector3d off = *a.surveyed - *b.surveyed;
  return off.head<2>().norm() >= kSame || (a.hasHeight && b.hasHeight && std::abs(off.z()) >= kSame);
}

}  // namespace

Verification verify(const Map& map, const std::vector<Landmark>& submitted, const Criteria& criteria) {
  Verification out;
  const LengthUnit unit = unitOf(map.units, map.epsg);
  const auto cm = [&](double meters) { return measured(meters, unit); };
  const auto deficient = [&](std::string what, std::string where, std::string advice) {
    out.deficiencies.push_back({std::move(what), std::move(where), std::move(advice)});
  };

  // Every surveyed mark once, from what was handed in and from the map.
  std::string renamed, asControl, disagree;
  std::vector<Landmark> handed;
  for (const auto& s : submitted) {
    if (!s.surveyed) continue;
    const auto same = std::find_if(handed.begin(), handed.end(),
                                   [&](const Landmark& k) { return folded(k.name) == folded(s.name) || sameMark(k, s); });
    if (same == handed.end())
      handed.push_back(s);
    else
      append(renamed, same->name + " and " + s.name), same->check = same->check && s.check;  // control wins
  }
  // Names first, so that a neighbor does not take the place of the point of that name.
  std::vector<const Landmark*> match(map.landmarks.size(), nullptr);
  std::vector<bool> taken(handed.size(), false);
  const auto pair = [&](const auto& same) {
    for (std::size_t i = 0; i < map.landmarks.size(); ++i)
      for (std::size_t k = 0; !match[i] && k < handed.size(); ++k)
        if (!taken[k] && same(map.landmarks[i], handed[k])) match[i] = &handed[k], taken[k] = true;
  };
  pair([](const Landmark& l, const Landmark& s) { return l.name == s.name; });
  pair([](const Landmark& l, const Landmark& s) { return folded(l.name) == folded(s.name); });
  pair([](const Landmark& l, const Landmark& s) { return sameMark(l, s); });

  std::vector<Landmark> all;
  const auto add = [&](Landmark l) {
    const auto same = std::find_if(all.begin(), all.end(), [&](const Landmark& k) { return sameMark(k, l); });
    if (same == all.end())
      all.push_back(std::move(l));
    else
      append(renamed, same->name + " and " + l.name), same->check = same->check && l.check;
  };
  for (std::size_t i = 0; i < map.landmarks.size(); ++i) {
    Landmark merged = map.landmarks[i];
    if (const Landmark* s = match[i]) {
      if (s->name != merged.name) append(renamed, merged.name + " and " + s->name);
      if (merged.surveyed && differs(merged, *s)) append(disagree, merged.name);
      if (s->check && !merged.check) append(asControl, merged.name), merged.check = true;
      merged.surveyed = s->surveyed, merged.hasHeight = s->hasHeight;
    }
    if (merged.surveyed) add(std::move(merged));
  }
  for (std::size_t k = 0; k < handed.size(); ++k)
    if (!taken[k]) {
      Landmark l = handed[k];
      l.seen.clear(), l.used = false;
      add(std::move(l));
    }

  Map measured = map;
  measured.landmarks.clear();
  std::string shaped, missing;
  for (Landmark& l : all) {
    PointResult point;
    point.name = l.name, point.check = l.check, point.hasHeight = l.hasHeight;
    bool onGround = false;
    point.at = l.surveyed->head<2>();
    point.outside = !criteria.area.empty() && !insideOutline(criteria.area, point.at);
    // A point cloud was measured before, by plugins/certifying-cloud.
    if (map.las) {
      point.automatic = true;
      point.hasFlat = l.horizontal && !l.seen.empty();
      point.hasHeight = l.hasHeight && l.vertical && !l.seen.empty();
    } else if (l.seen.empty() && map.origin && map.cloud) {
      const Eigen::Vector3d at = *l.surveyed - *map.origin;
      if (const auto found = snapLandmark(map, at.head<2>(), kBeside, [](std::size_t) { return true; })) {
        l.seen = {found->seen};
        point.automatic = true;
      } else if (const auto ground = l.hasHeight && l.vertical ? openGround(map, at.head<2>()) : std::nullopt) {
        l.seen = {*ground};
        l.horizontal = point.hasFlat = false;  // open ground says nothing about x and y
        point.automatic = onGround = true;
      }
    }
    point.offset = surveyOffset(map, l);
    const bool independent = !shapedThePath(map, l);
    if (point.outside && l.check) {
      point.note = "outside the approved area: not counted";
    } else if (!point.offset) {
      point.note = map.las      ? "no ground, corner or pole in the point cloud here"
                   : map.origin ? "not found in the map"
                                : "the map is not in survey coordinates";
      if (map.origin) append(missing, l.name), out.unmeasured += l.check;
    } else if (l.check && !independent) {
      point.note = "shaped or placed the path: not independent, left out";
      append(shaped, l.name);
    } else {
      point.counted = true;
      point.note = !map.las                           ? onGround          ? "open ground: height only"
                                                        : point.automatic ? "found automatically as a corner or pole"
                                                                          : "marked in the map"
                   : point.hasFlat && point.hasHeight ? "corner or pole, and ground height"
                   : point.hasFlat                    ? "corner or pole only"
                                                      : "ground height only";
      measured.landmarks.push_back(l);
      // Without its height, a check point that has one is only partly measured.
      if (map.las && l.check && l.hasHeight && !point.hasHeight) append(missing, l.name), ++out.unmeasured;
    }
    out.points.push_back(std::move(point));
  }
  out.check = accuracy(measured, true), out.control = accuracy(measured, false);

  if (!map.origin)
    deficient("The map is not in survey coordinates, so its accuracy cannot be measured.", "",
              "Adjust the map to surveyed control points, or georeference it, and submit it again.");
  if (!disagree.empty())
    deficient("The submitted coordinates differ from those that the map was given.", disagree,
              "Find which are right. Give the map the surveyed coordinates, adjust it again, and resubmit.");
  if (!renamed.empty())
    deficient("Points at one mark, or one point under different names; each mark is counted once.", renamed,
              "Give each surveyed mark one name, the same in the CSV and in the map.");
  if (!asControl.empty())
    deficient("The submitted CSV calls these check points, but the map used them as control points.", asControl,
              "A point that was used as control cannot check the map. Survey separate check points.");
  if (!shaped.empty())
    deficient("Check points that shaped or placed the path cannot test it.", shaped,
              "Keep check points out of Adjust from the start: process the recording again, or survey new ones.");
  if (!missing.empty())
    deficient(map.las ? "Surveyed points that could not be measured in the point cloud."
                      : "Surveyed points that are neither marked in the map nor found near a corner or pole.",
              missing,
              map.las ? "Survey points on open ground inside the area of the cloud, and check their coordinates."
                      : "Mark them in the map where they can be seen, or check their coordinates.");
  if (map.origin && out.check.points == 0)
    deficient("No independent check points, so the accuracy is not verified.", "",
              "Survey at least 30 check points that take no part in Adjust, spread over the whole site.");
  else if (out.check.points > 0 && out.check.points < kFull)
    deficient("Only " + std::to_string(out.check.points) + " check points; ASPRS asks for 30 and NSSDA for 20.", "",
              "Survey more check points, spread over the whole site. The figures here are an indication only.");

  const bool flatTested = !map.las || out.check.horizontals >= kFlat;
  if (!flatTested && out.check.points > 0)
    deficient(
        "Only " + std::to_string(out.check.horizontals) + " check points at corners or poles; horizontal accuracy is not tested.",
        "", "Survey at least 20 check points on building corners or poles that the scan shows from the side.");

  std::string blunders;
  for (const auto& p : out.points)
    if (p.counted && p.check &&
        (farBeyond(p.offset->head<2>().norm(), out.check.horizontal, out.check.horizontals) ||
         (p.hasHeight && farBeyond(std::abs(p.offset->z()), out.check.height, out.check.heights))))
      append(blunders, p.name);
  if (!blunders.empty())
    deficient("Errors far beyond those of the other check points; no accuracy class is stated.", blunders,
              "Find out why: check the survey of the point, its name, and where it was marked in the map.");
  if (leans(out.check.mean.x(), out.check.x, out.check.horizontals) ||
      leans(out.check.mean.y(), out.check.y, out.check.horizontals) ||
      leans(out.check.mean.z(), out.check.height, out.check.heights))
    deficient(
        "The check points are off in the same direction (a systematic error).",
        "mean error east " + cm(out.check.mean.x()) + ", north " + cm(out.check.mean.y()) + ", up " + cm(out.check.mean.z()),
        "Look for another height system or datum, or a wrong antenna offset.");

  const double flat = std::hypot(out.check.horizontal, criteria.surveyH), up = std::hypot(out.check.height, criteria.surveyV);
  const bool hasFlat = out.check.horizontals > 0, hasUp = out.check.heights > 0;
  if (hasFlat) out.nssdaH = horizontal95(out.check).value;
  if (hasUp) out.nssdaV = 1.96 * out.check.height;
  if (blunders.empty() && out.unmeasured == 0) {
    if (hasFlat && flatTested) out.classH = asprsClass(flat);
    if (hasUp) out.classV = asprsClass(up);
  }

  const auto missed = [&](const char* which, bool has, double value, double target) {
    if (!has || target <= 0 || value <= target + 0.0005) return false;
    std::vector<std::pair<double, std::string>> worst;
    for (const auto& p : out.points)
      if (p.counted && p.check)
        worst.emplace_back(which[0] == 'H' ? p.offset->head<2>().norm() : std::abs(p.offset->z()), p.name);
    std::sort(worst.rbegin(), worst.rend());
    std::string where;
    for (std::size_t i = 0; i < worst.size() && i < 3; ++i) append(where, worst[i].second + " (" + cm(worst[i].first) + ")");
    deficient(std::string(which) + " accuracy of " + cm(value) + " does not meet the target of " + cm(target) + ".",
              "worst at " + where,
              "Add control near the worst points and along the longest stretches without any, adjust again, and check the "
              "survey of those points.");
    return true;
  };
  const bool missedH = missed("Horizontal", hasFlat, flat, criteria.targetH);
  const bool missedV = missed("Vertical", hasUp, up, criteria.targetV);
  // A cloud may pass on its heights alone, if a height was asked for, or if nothing was.
  out.heightOnly = !flatTested && hasUp;
  const bool flatEnough = out.heightOnly ? criteria.targetH <= 0 || criteria.targetV > 0 : criteria.targetH <= 0 || hasFlat;
  const bool tested = out.check.points > 0 && out.unmeasured == 0 && blunders.empty() && flatEnough &&
                      (criteria.targetV <= 0 || hasUp) && (flatTested || hasUp);
  out.verdict = missedH || missedV                             ? Verdict::Misses
                : !tested                                      ? Verdict::NotVerified
                : criteria.targetH > 0 || criteria.targetV > 0 ? Verdict::Meets
                                                               : Verdict::Measured;

  // A point cloud and an approved area have this rule of their own: plugins/certifying-cloud and plugins/approved-area.
  const auto needs = [&](std::size_t have, const std::string& what, const char* advice) {
    if (have >= kPass) return false;
    if (out.verdict != Verdict::Misses) out.verdict = Verdict::NotVerified;
    deficient("Only " + std::to_string(have) + " check points" + what + "; a pass needs at least 20.", "", advice);
    return true;
  };
  if (!criteria.area.empty())
    judgeArea(out, criteria);
  else if (!map.las && out.check.points > 0 &&
           !needs(out.check.points, "", "Survey more check points, spread over the whole site.")) {
    if (criteria.targetV > 0) needs(out.check.heights, " with a height", "Survey the heights of more check points.");
    if (criteria.targetH > 0) needs(out.check.horizontals, " measured in x and y", "Survey x and y of more check points.");
  }

  if (map.origin && map.trajectory.size() > 1) {
    if (const auto doubt = doubtfulPoint(map))
      deficient("A surveyed point is contradicted by the others.", doubt->name,
                "Check its survey and where it was marked before adjusting to it.");
    for (const auto& advice : coverageAdvice(map))
      deficient("Weakness in the layout of the control.",
                advice.keyframe ? "near position " + std::to_string(*advice.keyframe + 1) + " of the path" : "", advice.text);
  }
  return out;
}

}  // namespace lio_sam_offline
