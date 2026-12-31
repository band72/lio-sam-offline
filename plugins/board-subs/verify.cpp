#include "verify.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "lio_sam_offline/adjustment.hpp"
#include "snap_landmark.hpp"

namespace lio_sam_offline {
namespace {

constexpr double kBeside = 0.5;    // metres: how far from its surveyed place an unmarked corner or pole may be
constexpr double kSame = 0.001;    // metres: coordinates that agree
constexpr std::size_t kFull = 30;  // check points that ASPRS asks for

std::string cm(double metres) {
  char text[32];
  std::snprintf(text, sizeof text, "%.1f cm", 100 * metres);
  return text;
}

void append(std::string& list, const std::string& name) { list += (list.empty() ? "" : ", ") + name; }

const Landmark* named(const std::vector<Landmark>& all, const std::string& name) {
  for (const auto& l : all)
    if (l.name == name) return &l;
  return nullptr;
}

bool differs(const Landmark& a, const Landmark& b) {
  const Eigen::Vector3d off = *a.surveyed - *b.surveyed;
  return off.head<2>().norm() >= kSame || (a.hasHeight && b.hasHeight && std::abs(off.z()) >= kSame);
}

}  // namespace

Verification verify(const Map& map, const std::vector<Landmark>& submitted, const Criteria& criteria) {
  Verification out;
  const auto deficient = [&](std::string what, std::string where, std::string advice) {
    out.deficiencies.push_back({std::move(what), std::move(where), std::move(advice)});
  };

  // Every surveyed point, from the map and from what was handed in.
  std::vector<Landmark> all;
  std::string disagree;
  for (const auto& l : map.landmarks) {
    Landmark merged = l;
    if (const Landmark* s = named(submitted, l.name); s && s->surveyed) {
      if (l.surveyed && differs(l, *s)) append(disagree, l.name);
      merged.surveyed = s->surveyed, merged.hasHeight = s->hasHeight;
    }
    if (merged.surveyed) all.push_back(std::move(merged));
  }
  for (const auto& s : submitted)
    if (s.surveyed && !named(map.landmarks, s.name)) {
      Landmark added = s;
      added.seen.clear(), added.used = false;
      all.push_back(std::move(added));
    }

  Map measured = map;
  measured.landmarks.clear();
  std::string shaped, missing;
  for (Landmark& l : all) {
    PointResult point;
    point.name = l.name, point.check = l.check, point.hasHeight = l.hasHeight;
    if (l.seen.empty() && map.origin && map.cloud) {
      const Eigen::Vector3d at = *l.surveyed - *map.origin;
      if (const auto found = snapLandmark(map, at.head<2>(), kBeside, [](std::size_t) { return true; })) {
        l.seen = {found->seen};
        point.automatic = true;
      }
    }
    point.offset = surveyOffset(map, l);
    const bool independent = influenceOf(map, l) == Influence::None;
    if (!point.offset) {
      point.note = map.origin ? "not found in the map" : "the map is not in survey coordinates";
      if (map.origin) append(missing, l.name);
    } else if (l.check && !independent) {
      point.note = "shaped or placed the path: not independent, left out";
      append(shaped, l.name);
    } else {
      point.counted = true;
      point.note = point.automatic ? "found automatically as a corner or pole" : "marked in the map";
      measured.landmarks.push_back(l);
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
  if (!shaped.empty())
    deficient("Check points that shaped or placed the path cannot test it.", shaped,
              "Keep check points out of Adjust from the start: process the recording again, or survey new ones.");
  if (!missing.empty())
    deficient("Surveyed points that are neither marked in the map nor found near a corner or pole.", missing,
              "Mark them in the map where they can be seen, or check their coordinates.");
  if (map.origin && out.check.points == 0)
    deficient("No independent check points, so the accuracy is not verified.", "",
              "Survey at least 30 check points that take no part in Adjust, spread over the whole site.");
  else if (out.check.points > 0 && out.check.points < kFull)
    deficient("Only " + std::to_string(out.check.points) + " check points; ASPRS asks for 30 and NSSDA for 20.", "",
              "Survey more check points, spread over the whole site. The figures here are an indication only.");

  std::string blunders;
  for (const auto& p : out.points)
    if (p.counted && p.check &&
        (farBeyond(p.offset->head<2>().norm(), out.check.horizontal, out.check.points) ||
         (p.hasHeight && farBeyond(std::abs(p.offset->z()), out.check.height, out.check.heights))))
      append(blunders, p.name);
  if (!blunders.empty())
    deficient("Errors far beyond those of the other check points; no accuracy class is stated.", blunders,
              "Find out why: check the survey of the point, its name, and where it was marked in the map.");
  if (leans(out.check.mean.x(), out.check.x, out.check.points) || leans(out.check.mean.y(), out.check.y, out.check.points) ||
      leans(out.check.mean.z(), out.check.height, out.check.heights))
    deficient(
        "The check points are off in the same direction (a systematic error).",
        "mean error east " + cm(out.check.mean.x()) + ", north " + cm(out.check.mean.y()) + ", up " + cm(out.check.mean.z()),
        "Look for another height system or datum, or a wrong antenna offset.");

  const double flat = std::hypot(out.check.horizontal, criteria.surveyH), up = std::hypot(out.check.height, criteria.surveyV);
  const bool hasFlat = out.check.horizontals > 0, hasUp = out.check.heights > 0;
  if (hasFlat) out.nssdaH = horizontal95(out.check).value;
  if (hasUp) out.nssdaV = 1.96 * out.check.height;
  if (blunders.empty()) {
    if (hasFlat) out.classH = asprsClass(flat);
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
  const bool tested =
      out.check.points > 0 && blunders.empty() && (criteria.targetH <= 0 || hasFlat) && (criteria.targetV <= 0 || hasUp);
  out.verdict = missedH || missedV                             ? Verdict::Misses
                : !tested                                      ? Verdict::NotVerified
                : criteria.targetH > 0 || criteria.targetV > 0 ? Verdict::Meets
                                                               : Verdict::Measured;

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
