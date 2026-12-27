#include "track_check.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "../../src/text_file.hpp"
#include "coordinates.hpp"
#include "georeference.hpp"
#include "lio_sam_offline/adjustment.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Vector3d;

double quantile(std::vector<double> v, double q) {
  const auto at = v.begin() + long(q * double(v.size() - 1) + 0.5);
  std::nth_element(v.begin(), at, v.end());
  return *at;
}

struct Fit {
  double heading = 0;
  Vector3d from = Vector3d::Zero(), to = from;  // `from` goes to `to`
  Vector3d operator()(const Vector3d& p) const { return Eigen::AngleAxisd(heading, Vector3d::UnitZ()) * (p - from) + to; }
};

// The level move that best brings the path onto the reference, without what lies far off once most agree.
Fit levelFit(const std::vector<Vector3d>& path, const std::vector<Vector3d>& reference) {
  std::vector<bool> keep(path.size(), true);
  Fit fit;
  for (int round = 0; round < 5; ++round) {
    fit = {};
    double n = 0, dot = 0, cross = 0;
    for (std::size_t i = 0; i < path.size(); ++i)
      if (keep[i]) fit.from += path[i], fit.to += reference[i], ++n;
    fit.from /= n, fit.to /= n;
    for (std::size_t i = 0; i < path.size(); ++i) {
      if (!keep[i]) continue;
      const Vector3d p = path[i] - fit.from, q = reference[i] - fit.to;
      dot += p.x() * q.x() + p.y() * q.y();
      cross += p.x() * q.y() - p.y() * q.x();
    }
    fit.heading = std::atan2(cross, dot);
    std::vector<double> off;
    for (std::size_t i = 0; i < path.size(); ++i) off.push_back((fit(path[i]) - reference[i]).norm());
    const double limit = std::max(3 * quantile(off, 0.5), 1e-3);
    auto now = keep;
    for (std::size_t i = 0; i < path.size(); ++i) now[i] = off[i] <= limit;
    if (now == keep) break;
    keep = std::move(now);
  }
  return fit;
}

struct Pair {
  std::size_t keyframe;
  Vector3d path;
  TrackPoint reference;
};
std::vector<Pair> pairsOf(const Map& map, const Reference& r, const Vector3d& lever, double offset = 0, std::size_t every = 1) {
  std::vector<Pair> out;
  for (std::size_t k = 0; k < map.trajectory.size(); k += every)
    if (const auto at = trackAt(r.points, map.trajectory[k].time - offset, r.longestGap))
      out.push_back({k, map.trajectory[k].transform() * lever, *at});
  return out;
}

std::vector<double> distancesOf(const Map& map) {
  std::vector<double> out(map.trajectory.size(), 0);
  for (std::size_t k = 1; k < out.size(); ++k)
    out[k] = out[k - 1] + (map.trajectory[k].position - map.trajectory[k - 1].position).norm();
  return out;
}

}  // namespace

Spread spreadOf(const std::vector<double>& values) {
  if (values.empty()) return {};
  Spread s;
  std::vector<double> size;
  for (const double v : values) {
    s.mean += v / double(values.size());
    s.rmse += v * v / double(values.size());
    size.push_back(std::abs(v));
  }
  s.rmse = std::sqrt(s.rmse);
  s.median = quantile(values, 0.5), s.within95 = quantile(size, 0.95), s.largest = quantile(size, 1);
  return s;
}

Comparison compare(const Map& map, const Reference& reference, const CompareOptions& options) {
  const auto pairs = pairsOf(map, reference, options.lever);
  if (pairs.size() < 3)
    throw std::runtime_error("only " + std::to_string(pairs.size()) +
                             " positions of the path have a reference at that time; at least 3 are needed");
  Comparison out;
  out.fitted = options.fit || !reference.placed;
  Fit fit;
  if (out.fitted) {
    std::vector<Vector3d> a, b;
    for (const auto& p : pairs) a.push_back(p.path), b.push_back(p.reference.position);
    fit = levelFit(a, b);
  }
  const auto distances = distancesOf(map);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const auto& p = pairs[i];
    const Vector3d here = fit(p.path);
    Difference d{p.keyframe, map.trajectory[p.keyframe].time,         distances[p.keyframe], here - p.reference.position, 0,
                 0,          std::numeric_limits<double>::quiet_NaN()};
    // The direction of travel, from the reference further along: a single step may be too short to have one.
    Vector3d ahead = Vector3d::Zero();
    for (std::size_t reach = 1; reach < pairs.size() && ahead.head<2>().norm() < 1; ++reach)
      ahead =
          pairs[std::min(i + reach, pairs.size() - 1)].reference.position - pairs[i >= reach ? i - reach : 0].reference.position;
    if (const double n = ahead.head<2>().norm(); n > 0) {
      const Eigen::Vector2d e = ahead.head<2>() / n;
      d.along = d.offset.head<2>().dot(e);
      d.across = e.x() * d.offset.y() - e.y() * d.offset.x();
    }
    if (reference.attitude)
      d.heading =
          std::remainder(map.trajectory[p.keyframe].rollPitchYaw.z() + fit.heading - p.reference.rollPitchYaw.z(), 2 * M_PI);
    out.at.push_back(d);
  }
  const auto spread = [&](auto of) {
    std::vector<double> v;
    for (const auto& d : out.at)
      if (const double x = of(d); std::isfinite(x)) v.push_back(x);
    return spreadOf(v);
  };
  out.horizontal = spread([](const Difference& d) { return d.horizontal(); });
  out.east = spread([](const Difference& d) { return d.offset.x(); });
  out.north = spread([](const Difference& d) { return d.offset.y(); });
  out.height = spread([](const Difference& d) { return d.offset.z(); });
  out.along = spread([](const Difference& d) { return d.along; });
  out.across = spread([](const Difference& d) { return d.across; });
  out.heading = spread([](const Difference& d) { return d.heading; });
  for (const double metres : {10.0, 50.0, 100.0, 500.0, 1000.0}) {
    std::vector<double> change;
    for (std::size_t i = 0, j = 0; i < out.at.size(); ++i) {
      while (j < out.at.size() && out.at[j].distance - out.at[i].distance < metres) ++j;
      if (j == out.at.size()) break;
      if (out.at[j].distance - out.at[i].distance < 1.5 * metres) change.push_back((out.at[j].offset - out.at[i].offset).norm());
    }
    if (change.size() >= 5) out.drift.push_back({metres, spreadOf(change)});
  }
  return out;
}

void writeDifferences(const Map& map, const Comparison& c, const std::string& path) {
  const double unit = unitOf(map.units, map.epsg).metres;
  std::string text = "time,distance,dx,dy,dz,horizontal,along,across,heading_deg\n";
  for (const auto& d : c.at) {
    text += format("%.6f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,", d.time, d.distance / unit, d.offset.x() / unit,
                   d.offset.y() / unit, d.offset.z() / unit, d.horizontal() / unit, d.along / unit, d.across / unit);
    text += (std::isfinite(d.heading) ? format("%.4f", d.heading * 180 / M_PI) : "") + "\n";
  }
  writeFile(path, text);
}

TimeOffset findTimeOffset(const Map& map, const Track& track, const Vector3d& lever, double range) {
  // Shapes only, so that a track that is placed badly, or not at all, does too.
  const Reference r = referenceFor(map, track, {0, range + 5});
  const std::size_t every = map.trajectory.size() / 1000 + 1;
  std::size_t most = 0;
  struct Try {
    double off = std::numeric_limits<double>::infinity();
    std::size_t used = 0;
  };
  const auto typical = [&](double seconds) -> Try {
    const auto pairs = pairsOf(map, r, lever, seconds, every);
    if (pairs.size() < 10) return {};
    std::vector<Vector3d> a, b;
    for (const auto& p : pairs) a.push_back(p.path), b.push_back(p.reference.position);
    const Fit fit = levelFit(a, b);
    std::vector<double> off;
    for (std::size_t i = 0; i < a.size(); ++i) off.push_back((fit(a[i]) - b[i]).norm());
    // Not the middle one: that jumps where two sides of the path trade places.
    std::sort(off.begin(), off.end());
    double sum = 0;
    const std::size_t n = std::max<std::size_t>(1, off.size() * 7 / 10);
    for (std::size_t i = 0; i < n; ++i) sum += off[i] * off[i];
    return {std::sqrt(sum / double(n)), pairs.size()};
  };
  constexpr double kStep = 0.25;
  const int steps = int(range / kStep);
  std::vector<Try> tries;
  for (int i = -steps; i <= steps; ++i) {
    tries.push_back(typical(i * kStep));
    most = std::max(most, tries.back().used);
  }
  if (most == 0) throw std::runtime_error("the path and the reference have too little time in common to compare their clocks");
  int best = -1;
  for (int i = 0; i < int(tries.size()); ++i)
    if (tries[std::size_t(i)].used * 2 >= most && (best < 0 || tries[std::size_t(i)].off < tries[std::size_t(best)].off))
      best = i;
  double low = (best - steps - 1) * kStep, high = low + 2 * kStep;
  while (high - low > 1e-3) {
    const double a = low + (high - low) / 3, b = high - (high - low) / 3;
    if (typical(a).off < typical(b).off)
      high = b;
    else
      low = a;
  }
  TimeOffset out;
  out.seconds = (low + high) / 2;
  out.after = typical(out.seconds).off;
  out.before = tries[std::size_t(steps)].off;
  const double nearby = std::min(typical(out.seconds - 0.5).off, typical(out.seconds + 0.5).off);
  out.certain = best > 0 && best + 1 < int(tries.size()) && nearby > 1.2 * out.after + 0.01;
  return out;
}

Corrected correct(const Map& map, const Track& track, const CorrectOptions& options) {
  constexpr double kBest = 0.005;  // metres: no trajectory is better, whatever its file says
  if (track.frame == Track::Local && !(map.origin && map.epsg == 0))
    throw std::runtime_error(
        "this trajectory has no coordinate system, so a map cannot be corrected with it; say which system it is in");
  Corrected out;
  out.map = map;
  if (!map.origin) {
    Track all = track;
    if (map.trajectory.empty()) throw std::runtime_error("this map has no trajectory to correct");
    useUnixTime(all, (map.trajectory.front().time + map.trajectory.back().time) / 2 - options.timeOffset);
    for (auto& p : all.points) p.time += options.timeOffset;
    out.map = georeference(map, fixesOf(all), options.epsg != 0 ? options.epsg : track.epsg, options.lever).map;
    out.placed = true;
  }
  const Reference r = referenceFor(out.map, track, {options.timeOffset, 5});
  std::vector<KnownPosition> known;
  std::vector<double> sigmas;
  for (const auto& p : pairsOf(out.map, r, options.lever)) {
    Vector3d sigma = p.reference.sigma;
    for (int i = 0; i < 3; ++i)
      sigma[i] = options.sigma > 0 ? options.sigma : std::max(kBest, sigma[i] > 0 ? sigma[i] : usualSigma(p.reference.quality));
    known.push_back({p.keyframe, out.map.trajectory[p.keyframe].time, p.reference.position, sigma});
    sigmas.push_back(sigma.norm() / std::sqrt(3.0));
  }
  if (known.size() < 3)
    throw std::runtime_error("only " + std::to_string(known.size()) +
                             " positions of the path have a reference at that time; at least 3 are needed");
  Adjustment a = adjust(out.map, known, options.lever);
  if (a.rejected * 2 > known.size())
    throw std::runtime_error(
        format("%zu of %zu positions of the reference contradict the shape of the path, so one of them, the clock or the "
               "accuracy given must be wrong; compare them first",
               a.rejected, known.size()));
  out.map = std::move(a.map);
  out.used = known.size() - a.rejected, out.rejected = a.rejected;
  out.largestMove = a.largestMove;
  out.sigma = quantile(sigmas, 0.5);
  return out;
}

std::vector<Finding> checkPath(const Map& map) {
  constexpr double kHole = 2;         // seconds
  constexpr double kJump = 0.5;       // metres
  constexpr std::size_t kAround = 5;  // steps on each side
  std::vector<Finding> out;
  const auto& path = map.trajectory;
  const LengthUnit u = unitOf(map.units, map.epsg);
  std::vector<double> speed(path.size(), 0);
  for (std::size_t k = 1; k < path.size(); ++k) {
    const double t = path[k].time - path[k - 1].time;
    speed[k] = t > 0 ? (path[k].position - path[k - 1].position).norm() / t : 0;
  }
  std::size_t scan = 0;
  for (std::size_t k = 1; k < path.size(); ++k) {
    const double t = path[k].time - path[k - 1].time, step = (path[k].position - path[k - 1].position).norm();
    if (!(t > 0)) {
      out.push_back({"The time does not increase here.", k - 1, k});
      continue;
    }
    while (scan < map.scans.size() && map.scans[scan].after < k - 1) ++scan;
    const bool measured = scan < map.scans.size() && map.scans[scan].after == k - 1;
    if (!map.scans.empty() && !measured && t > kHole)
      out.push_back({format("Nothing was mapped here for %.0f s, over %.1f %s.", t, step / u.metres, u.label), k - 1, k});
    std::vector<double> around;
    for (std::size_t i = std::max<std::size_t>(1, k > kAround ? k - kAround : 1); i < std::min(path.size(), k + kAround + 1); ++i)
      if (i + 1 < k || i > k + 1) around.push_back(speed[i]);  // one position that sticks out makes two fast steps
    if (around.size() >= 4 && step > kJump && speed[k] > 3 * std::max(quantile(around, 0.5), 0.3) &&
        speed[k] > 1.5 * quantile(around, 1))
      out.push_back({format("The path jumps %.2f %s here: %.1f %s/s, while %.1f is usual around it.", step / u.metres, u.label,
                            speed[k] / u.metres, u.label, quantile(around, 0.5) / u.metres),
                     k - 1, k});
  }
  if (map.accuracy.size() == path.size() && !path.empty()) {
    std::vector<double> all;
    for (const auto& a : map.accuracy) all.push_back(a.position.norm());
    const double limit = std::max(3 * quantile(all, 0.5), 0.05);
    for (std::size_t k = 0; k < all.size(); ++k) {
      if (all[k] <= limit) continue;
      const std::size_t first = k;
      double worst = 0;
      for (; k < all.size() && all[k] > limit; ++k) worst = std::max(worst, all[k]);
      out.push_back({format("The position is less certain here: up to %.2f %s.", worst / u.metres, u.label), first, k - 1});
    }
  }
  return out;
}

}  // namespace lio_sam_offline
