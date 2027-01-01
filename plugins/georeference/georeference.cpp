#include "georeference.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "coordinates.hpp"
#include "map_unit.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kLongestGap = 2;    // seconds between fixes that may be bridged
constexpr std::size_t kFewest = 10;  // positions to compare
constexpr double kSmallestPath = 5;  // meters from its middle, typically; less gives no reliable heading
constexpr double kAlwaysKept = 0.5;  // meters: never an outlier

double quantile(std::vector<double> v, double q) {
  const auto at = v.begin() + long(q * double(v.size() - 1) + 0.5);
  std::nth_element(v.begin(), at, v.end());
  return *at;
}
double rmse(const std::vector<double>& v) {
  double sum = 0;
  for (const double x : v) sum += x * x;
  return std::sqrt(sum / double(v.size()));
}

// Where the antenna was on the path and what GPS said at the same moments.
struct Pairs {
  std::vector<Vector3d> path, gps;
  int epsg;
};

Pairs match(const Map& map, const std::vector<GnssFix>& all, int epsg, const Vector3d& antenna) {
  if (map.trajectory.empty()) throw std::runtime_error("this map has no path, so GPS cannot place it; process the bag again");
  std::vector<GnssFix> fixes;
  for (const auto& f : all)
    // Some drivers send 0, 0 while they have no position.
    if (f.status >= 0 && std::isfinite(f.latitude) && std::isfinite(f.longitude) && std::isfinite(f.altitude) &&
        (f.latitude != 0 || f.longitude != 0))
      fixes.push_back(f);
  if (fixes.empty()) throw std::runtime_error("the recording has no GPS fixes");
  std::stable_sort(fixes.begin(), fixes.end(), [](const GnssFix& a, const GnssFix& b) { return a.stampNs < b.stampNs; });

  std::vector<Vector3d> places;
  std::vector<double> lat, lon;
  for (const auto& f : fixes) lat.push_back(f.latitude), lon.push_back(f.longitude);
  if (epsg == 0) epsg = utmZone(quantile(lat, 0.5), quantile(lon, 0.5));
  for (const auto& f : fixes) places.push_back({f.latitude, f.longitude, f.altitude});
  const auto grid = toGrid(places, epsg);

  Pairs out{{}, {}, epsg};
  for (const auto& p : map.trajectory) {
    const std::int64_t t = p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9);
    const auto next =
        std::lower_bound(fixes.begin(), fixes.end(), t, [](const GnssFix& f, std::int64_t at) { return f.stampNs < at; });
    if (next == fixes.end()) continue;
    const std::size_t i = std::size_t(next - fixes.begin());
    Vector3d at = grid[i];
    if (next->stampNs != t) {
      if (i == 0) continue;
      const double gap = double(next->stampNs - fixes[i - 1].stampNs) * 1e-9;
      if (gap > kLongestGap) continue;
      at = grid[i - 1] + double(t - fixes[i - 1].stampNs) * 1e-9 / gap * (grid[i] - grid[i - 1]);
    }
    out.path.push_back(p.transform() * antenna);
    out.gps.push_back(at);
  }
  if (out.path.empty())
    throw std::runtime_error("the GPS fixes are not from the same time as this map; import the recording it was made from");
  if (out.path.size() < kFewest)
    throw std::runtime_error("only " + std::to_string(out.path.size()) + " path positions have GPS; at least " +
                             std::to_string(kFewest) + " are needed");
  return out;
}

struct Fit {
  double heading = 0;
  Vector3d from = Vector3d::Zero(), to = from;  // `from` goes to `to`
  std::size_t used = 0;
  Vector3d operator()(const Vector3d& p) const { return Eigen::AngleAxisd(heading, Vector3d::UnitZ()) * (p - from) + to; }
};

// The best level move for the pairs in `keep`. `spread` is how far they typically are from their middle.
Fit fitOf(const Pairs& pairs, const std::vector<std::size_t>& keep, double* spread = nullptr) {
  Fit fit;
  const double n = double(fit.used = keep.size());
  for (const auto i : keep) fit.from += pairs.path[i] / n, fit.to += pairs.gps[i] / n;
  double dot = 0, cross = 0, squares = 0;
  for (const auto i : keep) {
    const Vector3d p = pairs.path[i] - fit.from, q = pairs.gps[i] - fit.to;
    dot += p.x() * q.x() + p.y() * q.y();
    cross += p.x() * q.y() - p.y() * q.x();
    squares += p.head<2>().squaredNorm();
  }
  fit.heading = std::atan2(cross, dot);
  if (spread) *spread = std::sqrt(squares / n);
  return fit;
}

std::vector<double> distances(const Pairs& pairs, const Fit& fit) {
  std::vector<double> off;
  for (std::size_t i = 0; i < pairs.path.size(); ++i) off.push_back((fit(pairs.path[i]) - pairs.gps[i]).head<2>().norm());
  return off;
}

Fit fitTo(const Pairs& pairs) {
  const std::size_t n = pairs.path.size();
  std::vector<std::size_t> keep(n);
  std::iota(keep.begin(), keep.end(), std::size_t{0});
  double spread = 0;
  Fit fit = fitOf(pairs, keep, &spread);
  double typical = quantile(distances(pairs, fit), 0.5);
  // Many bad fixes, such as reflections from buildings, would pull a fit to everything. So start from the pair of
  // positions whose fit suits most others best, and add all that agree until the choice settles.
  const std::size_t every = n / 100 + 1;
  for (const std::size_t apart : {n / 2, n / 3})
    for (std::size_t i = 0; i < n; i += every) {
      const std::size_t j = (i + apart) % n;
      if ((pairs.path[i] - pairs.path[j]).head<2>().norm() < kSmallestPath) continue;
      const Fit f = fitOf(pairs, {i, j});
      if (const double t = quantile(distances(pairs, f), 0.5); t < typical) typical = t, fit = f;
    }
  for (int round = 0; round < 30; ++round) {
    const auto off = distances(pairs, fit);
    typical = quantile(off, 0.5);
    std::vector<std::size_t> now;
    for (std::size_t i = 0; i < n; ++i)
      if (off[i] <= std::max(3 * typical, kAlwaysKept)) now.push_back(i);
    const bool settled = now == keep && round > 0;
    keep = std::move(now);
    fit = fitOf(pairs, keep, &spread);
    if (settled) break;
  }
  if (spread < kSmallestPath || spread < 3 * typical)
    throw std::runtime_error("the path is too short for GPS to tell which way it points; use control points instead");
  // Heights separately: GPS measures them less well, with other outliers.
  std::vector<double> rise;
  for (const auto i : keep) rise.push_back(pairs.gps[i].z() - pairs.path[i].z());
  fit.from.z() = 0;
  fit.to.z() = quantile(rise, 0.5);
  return fit;
}

template <class F>
GpsFit measure(const Pairs& pairs, const F& place) {
  std::vector<double> flat, up;
  for (std::size_t i = 0; i < pairs.path.size(); ++i) {
    const Vector3d off = place(pairs.path[i]) - pairs.gps[i];
    flat.push_back(off.head<2>().norm());
    up.push_back(std::abs(off.z()));
  }
  GpsFit out;
  out.compared = out.used = flat.size();
  out.horizontalMedian = quantile(flat, 0.5), out.horizontalRmse = rmse(flat);
  out.horizontal95 = quantile(flat, 0.95), out.horizontalMax = quantile(flat, 1);
  out.verticalMedian = quantile(up, 0.5), out.verticalRmse = rmse(up);
  return out;
}

}  // namespace

Georeferenced georeference(const Map& map, const std::vector<GnssFix>& fixes, int epsg, const Vector3d& antenna) {
  const auto control = std::count_if(map.landmarks.begin(), map.landmarks.end(),
                                     [](const Landmark& l) { return correctsHorizontal(l) && !l.seen.empty(); });
  if (map.origin &&
      (map.epsg == 0 || ((!map.unadjusted.empty() || map.history.placed || !map.history.placedBy.empty()) && control >= 2)))
    throw std::runtime_error("this map already has the coordinates of its control points, which are more accurate than GPS");
  if (epsg == 0 && !map.origin) epsg = map.epsg;
  const Pairs pairs = match(map, fixes, epsg, antenna);
  const Fit fit = fitTo(pairs);
  Georeferenced out{map, measure(pairs, fit)};
  out.fit.used = fit.used;
  out.fit.fitted = true;
  const Vector3d origin = chooseOrigin(fit.to);
  Eigen::Isometry3d move =
      Eigen::Translation3d(fit.to - origin) * Eigen::AngleAxisd(fit.heading, Vector3d::UnitZ()) * Eigen::Translation3d(-fit.from);
  for (auto* path : {&out.map.trajectory, &out.map.unadjusted})
    for (auto& p : *path) {
      p.position = move * p.position;
      p.rollPitchYaw.z() = std::remainder(p.rollPitchYaw.z() + fit.heading, 2 * M_PI);
    }
  out.map.cloud.reset(new MapCloud(*map.cloud));
#pragma omp parallel for
  for (std::ptrdiff_t i = 0; i < std::ptrdiff_t(out.map.cloud->size()); ++i) {  // signed for MSVC's OpenMP 2.0
    auto& p = (*out.map.cloud)[std::size_t(i)];
    p.getVector3fMap() = (move * p.getVector3fMap().cast<double>()).cast<float>();
  }
  out.map.origin = origin;
  out.map.accuracy.clear();  // that was of where it was before
  out.map.history.placed = out.map.history.movedWhole = false;
  out.map.history.placedBy.clear();
  out.map.history.leveledBy.clear();
  out.map.units = unitsAfterSystem(map, pairs.epsg);
  out.map.epsg = pairs.epsg;
  return out;
}

GpsFit compareWithGps(const Map& map, const std::vector<GnssFix>& fixes, const Vector3d& antenna) {
  const bool placed = map.origin && map.epsg != 0;
  const Pairs pairs = match(map, fixes, placed ? map.epsg : 0, antenna);
  if (placed) {
    const Vector3d origin = *map.origin;
    return measure(pairs, [&](const Vector3d& p) -> Vector3d { return p + origin; });
  }
  const Fit fit = fitTo(pairs);
  GpsFit out = measure(pairs, fit);
  out.used = fit.used;
  out.fitted = true;
  return out;
}

void importControl(Map& map, const std::string& csv, int epsg, Units units) {
  const bool surveyed =
      std::any_of(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return l.surveyed.has_value(); });
  if (epsg == 0) epsg = map.epsg;
  if (epsg != 0) crsName(epsg);
  if (map.epsg != 0 && epsg != map.epsg && (map.origin || surveyed))
    throw std::runtime_error("these points are in " + crsName(epsg) + ", but " +
                             (map.origin ? "the map is in " : "the points already here are in ") + crsName(map.epsg) +
                             (map.origin ? "; georeference the map in the points' system first" : ""));
  addSurveyed(map.landmarks, readLandmarks(csv, unitOf(units, epsg).meters));
  map.units = unitsAfterControl(units, epsg);
  map.epsg = epsg;
}

}  // namespace lio_sam_offline
