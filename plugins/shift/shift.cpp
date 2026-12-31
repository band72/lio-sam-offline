#include "shift.hpp"

#include <algorithm>
#include <cmath>
#include <map>

namespace lio_sam_offline {

using Eigen::Vector3d;

double PathShift::moved(std::size_t i, ShiftPart part) const {
  const Vector3d d = after[i] - before[i];
  return part == ShiftPart::Height ? d.z() : part == ShiftPart::Horizontal ? d.head<2>().norm() : d.norm();
}

std::optional<PathShift> pathShift(const std::vector<TrajectoryPoint>& before, const std::optional<Vector3d>& originBefore,
                                   const std::vector<TrajectoryPoint>& after, const std::optional<Vector3d>& originAfter) {
  std::map<double, std::size_t> at;
  // As many nodes need not be the same ones: one may have been inserted and another deleted.
  const bool byTime = !std::equal(before.begin(), before.end(), after.begin(), after.end(),
                                  [](const TrajectoryPoint& a, const TrajectoryPoint& b) { return a.time == b.time; });
  if (byTime)
    for (std::size_t k = 0; k < before.size(); ++k) at.emplace(before[k].time, k);
  PathShift out;
  out.startsJoined = originBefore.has_value() != originAfter.has_value();
  Vector3d shift = originBefore && originAfter ? Vector3d(*originBefore - *originAfter) : Vector3d(0, 0, 0);
  double along = 0;
  for (std::size_t k = 0; k < after.size(); ++k) {
    if (k > 0) along += (after[k].position - after[k - 1].position).norm();
    std::size_t was = k;
    if (byTime) {
      const auto same = at.find(after[k].time);
      if (same == at.end()) continue;
      was = same->second;
    }
    if (out.startsJoined && out.keyframe.empty()) shift = after[k].position - before[was].position;
    out.keyframe.push_back(k);
    out.before.push_back(before[was].position + shift);
    out.after.push_back(after[k].position);
    out.along.push_back(along);
    out.turned.push_back(std::remainder(after[k].rollPitchYaw.z() - before[was].rollPitchYaw.z(), 2 * M_PI) * 180 / M_PI);
  }
  if (out.keyframe.size() < 2) return std::nullopt;
  return out;
}

bool pathMoved(const std::vector<TrajectoryPoint>& before, const std::optional<Vector3d>& originBefore,
               const std::vector<TrajectoryPoint>& after, const std::optional<Vector3d>& originAfter) {
  if (originBefore != originAfter) return true;
  const auto s = pathShift(before, originBefore, after, originAfter);
  if (!s) return before.size() != after.size();
  return s->before != s->after;
}

ShiftSummary summarize(const PathShift& shift, ShiftPart part) {
  ShiftSummary s;
  const double n = double(shift.after.size());
  for (std::size_t i = 0; i < shift.after.size(); ++i) {
    const double v = shift.moved(i, part);
    if (std::abs(v) > std::abs(s.largest)) s.largest = v, s.largestAt = i;
    if (std::abs(shift.turned[i]) > std::abs(s.turned)) s.turned = shift.turned[i];
    s.mean += v / n, s.rms += v * v / n;
  }
  s.rms = std::sqrt(s.rms);
  return s;
}

int enlargementFor(const PathShift& shift) {
  constexpr double kShare = 0.05;  // of the size of the path: what the largest movement should at least be drawn as, about
  const double largest = summarize(shift, ShiftPart::Total).largest;
  if (largest < 1e-6) return 1;
  Vector3d low = shift.after[0], high = low;
  for (const auto& p : shift.after) low = low.cwiseMin(p), high = high.cwiseMax(p);
  const double wanted = kShare * (high - low).norm() / largest;
  int best = 1;
  for (int k : {2, 5, 10, 20, 50, 100, 200, 500, 1000})
    if (std::abs(std::log(k / wanted)) < std::abs(std::log(best / wanted))) best = k;
  return best;
}

Vector3d drawnAt(const PathShift& shift, std::size_t i, double enlarged, double progress) {
  return shift.after[i] - enlarged * (1 - progress) * (shift.after[i] - shift.before[i]);
}

Vector3d besideAt(const PathShift& shift, std::size_t i) {
  // Where the scanner stood still, the way it went before and after counts.
  for (std::size_t reach = 1; reach < shift.after.size(); reach *= 2) {
    const Vector3d way = shift.after[std::min(i + reach, shift.after.size() - 1)] - shift.after[i > reach ? i - reach : 0];
    if (way.head<2>().norm() > 0.01) return Vector3d(-way.y(), way.x(), 0).normalized();
  }
  return {0, 1, 0};
}

Vector3d shiftColor(ShiftPart part, double share) {
  static const std::vector<Vector3d> kHeat{
      {0.20, 0.45, 1.0}, {0.10, 0.85, 0.95}, {0.25, 0.90, 0.35}, {1.0, 0.90, 0.15}, {1.0, 0.20, 0.15}};
  static const std::vector<Vector3d> kUpDown{{0.20, 0.50, 1.0}, {0.62, 0.64, 0.68}, {1.0, 0.25, 0.15}};
  const auto& stops = part == ShiftPart::Height ? kUpDown : kHeat;
  if (part == ShiftPart::Height) share = (share + 1) / 2;
  const double at = std::clamp(share, 0.0, 1.0) * double(stops.size() - 1);
  const std::size_t i = std::min(std::size_t(at), stops.size() - 2);
  return stops[i] + (at - double(i)) * (stops[i + 1] - stops[i]);
}

}  // namespace lio_sam_offline
