#include "imu_solve.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "lio_sam_offline/bag_reader.hpp"

namespace lio_sam_offline {

namespace {

constexpr double kDegree = 180 / M_PI;

struct Enough {};  // stops reading once the trace is long enough

Eigen::Vector3d meanOf(const std::vector<Eigen::Vector3d>& v, const ImuStretch& s) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (std::size_t i = s.from; i < s.to; ++i) sum += v[i];
  return sum / double(s.to - s.from);
}

// The first sample at or after `seconds`.
std::size_t at(const ImuTrace& t, double seconds) {
  return std::size_t(std::lower_bound(t.seconds.begin(), t.seconds.end(), seconds) - t.seconds.begin());
}

Eigen::Vector3d across(const Eigen::Vector3d& v, const Eigen::Vector3d& up) { return v - v.dot(up) * up; }

double angle(const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return std::atan2(a.cross(b).norm(), a.dot(b)) * kDegree; }

// The root mean square angle of the readings from `direction`.
double spread(const std::vector<Eigen::Vector3d>& readings, const Eigen::Vector3d& direction) {
  if (readings.empty()) return 0;
  double sum = 0;
  for (const auto& r : readings) sum += std::pow(r.norm() > 0 ? angle(r, direction) : 0, 2);
  return std::sqrt(sum / double(readings.size()));
}

// The nearest signed axis, if within 10°.
bool snap(const Eigen::Vector3d& v, Eigen::Vector3d& out) {
  Eigen::Index axis;
  v.cwiseAbs().maxCoeff(&axis);
  out = Eigen::Vector3d::Zero();
  out(axis) = v(axis) < 0 ? -1 : 1;
  return angle(v, out) <= 10;
}

}  // namespace

ImuTrace traceOf(const std::vector<ImuSample>& samples, bool inG, double gravity) {
  ImuTrace t;
  for (const auto& s : samples) {
    t.seconds.push_back(double(s.stampNs - samples.front().stampNs) * 1e-9);
    t.acceleration.push_back(inG ? Eigen::Vector3d(s.linearAcceleration * gravity) : s.linearAcceleration);
    t.angularVelocity.push_back(s.angularVelocity);
  }
  return t;
}

ImuTrace readImuTrace(const std::string& recording, const std::string& topic, bool inG, double gravity, double seconds) {
  std::vector<ImuSample> samples;
  BagHandlers h;
  h.imuTopic = topic;
  h.onImu = [&](const ImuSample& s) {
    if (!samples.empty() && double(s.stampNs - samples.front().stampNs) * 1e-9 >= seconds) throw Enough{};
    samples.push_back(s);
  };
  try {
    readBag(recording, h);
  } catch (const Enough&) {
  }
  if (samples.empty()) throw std::runtime_error("The recording has no IMU readings on " + topic + ".");
  return traceOf(samples, inG, gravity);
}

ImuStretch findStill(const ImuTrace& t) {
  ImuStretch best;
  double calmest = std::numeric_limits<double>::infinity();
  if (t.seconds.empty()) return best;
  for (double from = 0; from + 1 <= t.seconds.back() + 1e-9; from += 0.1) {
    const ImuStretch s{at(t, from), at(t, from + 1)};
    if (s.to - s.from < 2) continue;
    double sum = 0, squares = 0;
    for (std::size_t i = s.from; i < s.to; ++i) {
      const double n = t.acceleration[i].norm();
      sum += n, squares += n * n;
    }
    const double count = double(s.to - s.from), variance = squares / count - std::pow(sum / count, 2);
    if (variance < calmest - 1e-12) calmest = variance, best = s;
  }
  if (best.empty()) best = {0, t.seconds.size()};  // shorter than a second: all of it
  return best;
}

ImuStretch findPullingAway(const ImuTrace& t, const ImuStretch& still) {
  if (still.empty()) return {};
  const Eigen::Vector3d rest = meanOf(t.acceleration, still), up = rest.normalized();
  // From the first reading of a run of 0.05 s that all push across gravity, for half a second.
  std::size_t run = 0;
  for (std::size_t i = still.to; i < t.seconds.size(); ++i) {
    run = across(t.acceleration[i] - rest, up).norm() > 0.3 ? run + 1 : 0;
    if (run == 0) continue;
    const std::size_t first = i + 1 - run;
    if (t.seconds[i] - t.seconds[first] < 0.05) continue;
    const ImuStretch s{first, at(t, t.seconds[first] + 0.5)};
    return s.to - s.from >= 2 ? s : ImuStretch{};
  }
  return {};
}

SolvedMounting solveMounting(const ImuTrace& t, const ImuStretch& still, const ImuStretch& away) {
  SolvedMounting out;
  if (still.empty()) {
    out.problem = "The IMU is never still: stand the vehicle still for a second or two.";
    return out;
  }
  const Eigen::Vector3d rest = meanOf(t.acceleration, still), up = rest.normalized();
  if (away.empty()) {
    out.problem = "There is no push forward after standing still: drive off after standing still for a second.";
    return out;
  }
  const Eigen::Vector3d push = across(meanOf(t.acceleration, away) - rest, up);
  if (push.norm() < 0.1) {
    out.problem = "That stretch has no push across gravity: mark the moment the vehicle pulls away.";
    return out;
  }
  const Eigen::Vector3d forward = push.normalized(), left = up.cross(forward);
  out.rot.row(0) = forward, out.rot.row(1) = left, out.rot.row(2) = up;
  out.rpy = out.rot.transpose();

  std::vector<Eigen::Vector3d> ups(t.acceleration.begin() + long(still.from), t.acceleration.begin() + long(still.to));
  std::vector<Eigen::Vector3d> pushes;
  for (std::size_t i = away.from; i < away.to; ++i) pushes.push_back(across(t.acceleration[i] - rest, up));
  out.spreadUp = spread(ups, up);
  out.spreadForward = spread(pushes, forward);

  Eigen::Vector3d f, u;
  if (snap(forward, f) && snap(up, u) && f.cwiseAbs() != u.cwiseAbs()) {
    out.canRound = true;
    out.roundedRot.row(0) = f, out.roundedRot.row(1) = u.cross(f), out.roundedRot.row(2) = u;
    out.roundedRot = out.roundedRot.array() + 0.0;  // not -0
    out.roundingOff = Eigen::AngleAxisd(out.roundedRot * out.rot.transpose()).angle() * kDegree;
  }
  return out;
}

}  // namespace lio_sam_offline
