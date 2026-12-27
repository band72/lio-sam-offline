#include "track.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "../../src/text_file.hpp"
#include "coordinates.hpp"

namespace lio_sam_offline {
namespace {

using Eigen::Quaterniond;
using Eigen::Vector3d;

constexpr double kGpsEpoch = 315964800, kWeek = 604800;  // seconds
constexpr double kHoleSeconds = 2;                       // without scans, between keyframes: part of the path was deleted

Quaterniond rotationOf(const Vector3d& rollPitchYaw) {
  return Eigen::AngleAxisd(rollPitchYaw.z(), Vector3d::UnitZ()) * Eigen::AngleAxisd(rollPitchYaw.y(), Vector3d::UnitY()) *
         Eigen::AngleAxisd(rollPitchYaw.x(), Vector3d::UnitX());
}

// The angle from the north line of the grid, on the map, to true north, counter-clockwise.
std::vector<double> convergence(const std::vector<Vector3d>& places, const std::vector<Vector3d>& grid, int epsg) {
  auto north = places;
  const auto step = [](double latitude) { return latitude < 89 ? 1e-5 : -1e-5; };
  for (auto& p : north) p.x() += step(p.x());
  north = toGrid(north, epsg);
  std::vector<double> out(places.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    const Vector3d d = (north[i] - grid[i]) * (step(places[i].x()) > 0 ? 1 : -1);
    out[i] = std::atan2(-d.x(), d.y());
  }
  return out;
}

std::vector<Vector3d> positionsOf(const Track& t) {
  std::vector<Vector3d> out;
  out.reserve(t.points.size());
  for (const auto& p : t.points) out.push_back(p.position);
  return out;
}

// How fast the track passes point `i`, for a curve through it. Limited, so that the curve does not swing out where
// the speed changes suddenly, such as after a stop.
Vector3d speedAt(const std::vector<TrackPoint>& p, std::size_t i, double longestGap) {
  const auto step = [&](std::size_t a) { return Vector3d((p[a + 1].position - p[a].position) / (p[a + 1].time - p[a].time)); };
  const auto joined = [&](std::size_t a) {
    const double gap = p[a + 1].time - p[a].time;
    return gap > 0 && gap <= longestGap;
  };
  const bool before = i > 0 && joined(i - 1), after = i + 1 < p.size() && joined(i);
  if (!before && !after) return Vector3d::Zero();
  if (!before) return step(i);
  if (!after) return step(i - 1);
  const Vector3d a = step(i - 1), b = step(i);
  const double ta = p[i].time - p[i - 1].time, tb = p[i + 1].time - p[i].time;
  const Vector3d speed = (tb * a + ta * b) / (ta + tb);
  const double most = 2 * std::min(a.norm(), b.norm()), is = speed.norm();
  return is > most ? Vector3d(speed * (most / is)) : speed;
}

// Every measured position of the map's path, in order of time.
std::vector<TrackPoint> measured(const Map& map, bool scans) {
  std::vector<TrackPoint> out;
  const auto& path = map.trajectory;
  const bool known = map.accuracy.size() == path.size();
  const auto keyframe = [&](std::size_t k) {
    TrackPoint p;
    p.time = path[k].time, p.position = path[k].position, p.rollPitchYaw = path[k].rollPitchYaw;
    if (known) p.sigma = map.accuracy[k].position, p.attitudeSigma = map.accuracy[k].attitude;
    return p;
  };
  if (!scans || map.scans.empty()) {
    for (std::size_t k = 0; k < path.size(); ++k) out.push_back(keyframe(k));
    return out;
  }
  auto scan = map.scans.begin();
  for (std::size_t k = 0; k < path.size(); ++k) {
    out.push_back(keyframe(k));
    const auto from = scan;
    while (scan != map.scans.end() && scan->after == k) ++scan;
    if (from == scan || k + 1 == path.size()) {
      for (auto s = from; s != scan; ++s) {  // after the last keyframe: nothing to meet
        const Eigen::Isometry3d at = path[k].transform() * s->pose;
        TrackPoint p = out.back();
        p.time = double(s->timeNs) * 1e-9, p.position = at.translation(), p.rollPitchYaw = rollPitchYawOf(at.linear());
        out.push_back(p);
      }
      continue;
    }
    // The last of them is the next keyframe itself. Loop closures and edits moved the keyframes since; what that
    // changed between these two is spread over the scans between them.
    const auto& last = *(scan - 1);
    const Eigen::Isometry3d left = last.pose.inverse() * path[k].transform().inverse() * path[k + 1].transform();
    const Eigen::AngleAxisd turn(left.linear());
    const double begin = path[k].time, span = double(last.timeNs) * 1e-9 - begin;
    for (auto s = from; s + 1 != scan; ++s) {
      const double part = span > 0 ? (double(s->timeNs) * 1e-9 - begin) / span : 0;
      const Eigen::Isometry3d share =
          Eigen::Translation3d(part * left.translation()) * Eigen::AngleAxisd(part * turn.angle(), turn.axis());
      const Eigen::Isometry3d at = path[k].transform() * s->pose * share;
      TrackPoint p;
      p.time = double(s->timeNs) * 1e-9, p.position = at.translation(), p.rollPitchYaw = rollPitchYawOf(at.linear());
      if (known) {
        p.sigma = map.accuracy[k].position.cwiseMax(map.accuracy[k + 1].position);
        p.attitudeSigma = map.accuracy[k].attitude.cwiseMax(map.accuracy[k + 1].attitude);
      }
      out.push_back(p);
    }
  }
  return out;
}

}  // namespace

Clock clockFrom(const std::string& text) {
  if (text == "unix") return Clock::Unix;
  if (text == "gps-week") return Clock::GpsWeek;
  if (text == "utc-week") return Clock::UtcWeek;
  if (text == "gps") return Clock::GpsEpoch;
  throw std::runtime_error("'" + text + "' is not a clock; use unix, gps-week, utc-week or gps");
}

int leapSeconds(double t) {
  // Unix times from which one more applies: 1981-07 to 2017-01. None has been announced since.
  static constexpr double kSince[] = {362793600, 394329600,  425865600,  489024000,  567993600,  631152000,
                                      662688000, 709948800,  741484800,  773020800,  820454400,  867715200,
                                      915148800, 1136073600, 1230768000, 1341100800, 1435708800, 1483228800};
  return int(std::upper_bound(std::begin(kSince), std::end(kSince), t) - std::begin(kSince));
}

double gpsWeekSeconds(double t) {
  const double gps = t - kGpsEpoch + leapSeconds(t);
  return gps - std::floor(gps / kWeek) * kWeek;
}

const char* qualityName(int quality) {
  static constexpr const char* kNames[] = {"unknown", "fixed", "float", "SBAS", "DGPS", "single", "PPP"};
  return kNames[quality >= 1 && quality <= 6 ? quality : 0];
}
double usualSigma(int quality) {
  static constexpr double kMetres[] = {2, 0.02, 0.3, 1, 0.7, 2, 0.1};
  return kMetres[quality >= 1 && quality <= 6 ? quality : 0];
}

Track trackOf(const Map& map, const Sampling& sampling) {
  if (map.trajectory.empty()) throw std::runtime_error("this map has no trajectory");
  Track out;
  out.attitude = true;
  if (map.origin && map.epsg != 0) out.frame = Track::Grid, out.epsg = map.epsg;
  out.points = measured(map, sampling.how != Sampling::Keyframes);
  if (sampling.how == Sampling::EveryScan && map.scans.empty())
    out.notes.push_back("This map did not record the scans between its keyframes, so only the keyframes are here.");
  if (sampling.how == Sampling::FixedRate) {
    if (!(sampling.rate > 0) || sampling.rate > 1000)
      throw std::runtime_error("the rate must be above 0, and 1000 per second at most");
    const auto from = std::move(out.points);
    out.points.clear();
    // Counted from a whole second, so that files from different sources have the same times.
    const double first = std::ceil(from.front().time * sampling.rate - 1e-6);
    const double count = std::floor(from.back().time * sampling.rate + 1e-6) - first;
    if (count > 2e7) throw std::runtime_error("that would be more than 20 million positions; choose a lower rate");
    // Without scans between the keyframes, a long time between two may just be a stop.
    const double longest = map.scans.empty() ? 1e9 : kHoleSeconds;
    for (double i = 0; i <= count; ++i)
      if (const auto p = trackAt(from, std::clamp((first + i) / sampling.rate, from.front().time, from.back().time), longest))
        out.points.push_back(*p);
    out.notes.push_back(map.scans.empty()
                            ? "Positions between keyframes are interpolated: this map did not record the scans between them."
                            : "Positions between scans are interpolated.");
  }
  if (map.origin)
    for (auto& p : out.points) p.position += *map.origin;
  return out;
}

Track trackOf(const std::vector<GnssFix>& fixes) {
  Track out;
  out.frame = Track::Places;
  for (const auto& f : fixes) {
    // Some drivers send 0, 0 while they have no position.
    if (f.status < 0 || !std::isfinite(f.latitude) || !std::isfinite(f.longitude) || !std::isfinite(f.altitude) ||
        (f.latitude == 0 && f.longitude == 0))
      continue;
    TrackPoint p;
    p.time = double(f.stampNs) * 1e-9;
    p.position = {f.latitude, f.longitude, f.altitude};
    out.points.push_back(p);
  }
  if (out.points.empty()) throw std::runtime_error("the recording has no GPS fixes");
  return out;
}

std::vector<GnssFix> fixesOf(const Track& track) {
  std::vector<GnssFix> out;
  for (const auto& p : asPlaces(track).points)
    out.push_back({std::llround(p.time * 1e9), 0, p.position.x(), p.position.y(), p.position.z()});
  return out;
}

Track asPlaces(const Track& track) {
  if (track.frame == Track::Places) return track;
  if (track.frame == Track::Local)
    throw std::runtime_error(
        "this trajectory has no coordinate system, so its place on Earth is not known; georeference it first");
  Track out = track;
  out.frame = Track::Places;
  out.epsg = 0;
  const auto grid = positionsOf(track), places = fromGrid(grid, track.epsg);
  const auto turn = track.attitude ? convergence(places, grid, track.epsg) : std::vector<double>(places.size(), 0);
  for (std::size_t i = 0; i < places.size(); ++i) {
    out.points[i].position = places[i];
    out.points[i].rollPitchYaw.z() = std::remainder(track.points[i].rollPitchYaw.z() - turn[i], 2 * M_PI);
  }
  return out;
}

Track inGrid(const Track& track, int epsg) {
  if (track.frame == Track::Grid && track.epsg == epsg) return track;
  Track out = asPlaces(track);
  out.frame = Track::Grid;
  out.epsg = epsg;
  const auto places = positionsOf(out), grid = toGrid(places, epsg);
  const auto turn = track.attitude ? convergence(places, grid, epsg) : std::vector<double>(places.size(), 0);
  for (std::size_t i = 0; i < places.size(); ++i) {
    out.points[i].position = grid[i];
    out.points[i].rollPitchYaw.z() = std::remainder(out.points[i].rollPitchYaw.z() + turn[i], 2 * M_PI);
  }
  return out;
}

std::string convertedFrom(const Track& track, const Map& map) {
  if (track.frame == Track::Local || !map.origin || map.epsg == 0) return "";
  if (track.frame == Track::Places) return "latitude and longitude (WGS 84)";
  return track.epsg == map.epsg ? "" : crsName(track.epsg) + " (EPSG:" + std::to_string(track.epsg) + ")";
}

void useUnixTime(Track& track, double near) {
  if (track.clock == Clock::Unix || track.points.empty()) return;
  auto& points = track.points;
  double shift = kGpsEpoch - (track.clock == Clock::UtcWeek ? 0 : leapSeconds(near));
  if (track.clock != Clock::GpsEpoch) {
    // Across Saturday midnight the count starts again.
    double weeks = 0;
    for (std::size_t i = 1; i < points.size(); ++i) {
      points[i].time += weeks;
      if (points[i].time < points[i - 1].time - kWeek / 2) points[i].time += kWeek, weeks += kWeek;
    }
    shift += std::round((near - shift - (points.front().time + points.back().time) / 2) / kWeek) * kWeek;
  }
  for (auto& p : points) p.time += shift;
  track.clock = Clock::Unix;
}

std::optional<TrackPoint> trackAt(const std::vector<TrackPoint>& p, double time, double longestGap) {
  const auto next = std::lower_bound(p.begin(), p.end(), time, [](const TrackPoint& a, double t) { return a.time < t; });
  if (next == p.end()) return std::nullopt;
  if (next->time == time) return *next;
  if (next == p.begin()) return std::nullopt;
  const std::size_t j = std::size_t(next - p.begin()), i = j - 1;
  const TrackPoint &a = p[i], &b = p[j];
  const double gap = b.time - a.time;
  if (gap > longestGap) return std::nullopt;
  const double s = (time - a.time) / gap, r = 1 - s;
  TrackPoint out;
  out.time = time;
  out.position = r * r * (1 + 2 * s) * a.position + s * s * (3 - 2 * s) * b.position +
                 gap * (s * r * r * speedAt(p, i, longestGap) - s * s * r * speedAt(p, j, longestGap));
  out.rollPitchYaw = rollPitchYawOf(rotationOf(a.rollPitchYaw).slerp(s, rotationOf(b.rollPitchYaw)).toRotationMatrix());
  const auto worse = [](const Vector3d& x, const Vector3d& y) -> Vector3d {  // unknown if either is
    return (x.array() == 0 || y.array() == 0).select(0, x.cwiseMax(y));
  };
  out.sigma = worse(a.sigma, b.sigma);
  out.attitudeSigma = worse(a.attitudeSigma, b.attitudeSigma);
  out.quality = a.quality == b.quality ? a.quality : usualSigma(a.quality) > usualSigma(b.quality) ? a.quality : b.quality;
  return out;
}

Reference referenceFor(const Map& map, const Track& track, const ReferenceOptions& options) {
  if (map.trajectory.empty()) throw std::runtime_error("this map has no trajectory to compare");
  if (track.points.empty()) throw std::runtime_error("the reference trajectory has no positions");
  const double begin = map.trajectory.front().time, end = map.trajectory.back().time;
  Track t = track;
  useUnixTime(t, (begin + end) / 2 - options.timeOffset);
  for (auto& p : t.points) p.time += options.timeOffset;
  std::stable_sort(t.points.begin(), t.points.end(), [](const auto& a, const auto& b) { return a.time < b.time; });
  t.points.erase(std::unique(t.points.begin(), t.points.end(), [](const auto& a, const auto& b) { return a.time == b.time; }),
                 t.points.end());
  const double first = t.points.front().time, last = t.points.back().time;
  t.points.erase(std::remove_if(t.points.begin(), t.points.end(),
                                [&](const auto& p) { return p.time < begin - options.margin || p.time > end + options.margin; }),
                 t.points.end());
  if (t.points.size() < 2 || t.points.back().time < begin || t.points.front().time > end) {
    const double off = first > end ? first - end : begin - last;
    throw std::runtime_error("the reference is not from the same time as this map" +
                             (off > 0 ? format(": it is %.0f s %s. If its clock is different, give a time offset", off,
                                               first > end ? "later" : "earlier")
                                      : std::string()));
  }

  Reference out;
  out.attitude = t.attitude;
  if (map.origin) {
    if (map.epsg != 0) {
      if (t.frame != Track::Local) t = inGrid(t, map.epsg), out.placed = true;
    } else if (t.frame == Track::Places) {
      throw std::runtime_error(
          "this map has coordinates, but in an unnamed system, so latitudes and longitudes cannot be compared with it");
    } else {
      out.placed = true;  // the same unnamed system, as with control points
    }
    if (out.placed) out.origin = *map.origin;
  } else if (t.frame == Track::Places) {
    const auto& middle = t.points[t.points.size() / 2].position;
    t = inGrid(t, map.epsg != 0 ? map.epsg : utmZone(middle.x(), middle.y()));
  }
  if (!out.placed) out.origin = chooseOrigin(t.points.front().position);
  for (auto& p : t.points) p.position -= out.origin;

  std::vector<double> gaps;
  for (std::size_t i = 1; i < t.points.size(); ++i) gaps.push_back(t.points[i].time - t.points[i - 1].time);
  std::nth_element(gaps.begin(), gaps.begin() + long(gaps.size() / 2), gaps.end());
  out.longestGap = std::max(2.0, 3 * gaps[gaps.size() / 2]);  // a path of keyframes is not evenly spaced
  out.points = std::move(t.points);
  return out;
}

}  // namespace lio_sam_offline
