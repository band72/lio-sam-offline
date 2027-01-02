#include "coordinates.hpp"
#include "lio_sam_offline/adjustment.hpp"

#include "big_stack.hpp"
#include "text_file.hpp"
#include "lio_sam_offline/path_edit.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/GPSFactor.h>  // for Windows: the base class it shares comes from gtsam.dll
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/expressions.h>

#include <boost/math/distributions/chi_squared.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

using Eigen::Vector3d;
using gtsam::symbol_shorthand::L;  // landmark position
using gtsam::symbol_shorthand::X;  // keyframe pose

using namespace trust;
constexpr double kSameSystem = 1000;    // meters between control points and GPS; more means different systems
constexpr double kMinimumSpread = 1.0;  // meters between surveyed landmarks

// The error of GNSS positions changes slowly: many in a row are hardly better than one. So each is taken as the true
// position, plus an error of its stated size that wanders with this time constant, plus a little of its own.
constexpr double kWander = 30;     // seconds
constexpr double kOwnShare = 0.3;  // of the stated accuracy, or more if they jump about more
constexpr double kOutlier = 3;     // times that: from here on a position loses its say

using ErrorState = gtsam::Vector3;  // that wandering error, in standard deviations
using gtsam::symbol_shorthand::E;

class KnownPositionFactor : public gtsam::NoiseModelFactor2<gtsam::Pose3, ErrorState> {
 public:
  KnownPositionFactor(gtsam::Key at, gtsam::Key error, const KnownPosition& known, const Vector3d& lever,
                      const gtsam::SharedNoiseModel& noise)
      : NoiseModelFactor2(noise, at, error), known_(known), lever_(lever) {}
  gtsam::Vector evaluateError(const gtsam::Pose3& at, const ErrorState& error,
                              boost::optional<gtsam::Matrix&> byPose = boost::none,
                              boost::optional<gtsam::Matrix&> byError = boost::none) const override {
    gtsam::Matrix36 jacobian;
    const Vector3d point = at.transformFrom(gtsam::Point3(lever_ + known_.moved), jacobian);
    const Vector3d scale = known_.sigma.cwiseInverse();
    if (byPose) *byPose = scale.asDiagonal() * jacobian;
    if (byError) *byError = gtsam::I_3x3;
    return scale.cwiseProduct(point - known_.position) + error;
  }

 private:
  KnownPosition known_;
  Vector3d lever_;
};

class WanderFactor : public gtsam::NoiseModelFactor2<ErrorState, ErrorState> {
 public:
  WanderFactor(gtsam::Key before, gtsam::Key now, double kept)
      : NoiseModelFactor2(gtsam::noiseModel::Isotropic::Sigma(3, std::sqrt(1 - kept * kept)), before, now), kept_(kept) {}
  gtsam::Vector evaluateError(const ErrorState& before, const ErrorState& now,
                              boost::optional<gtsam::Matrix&> byBefore = boost::none,
                              boost::optional<gtsam::Matrix&> byNow = boost::none) const override {
    if (byBefore) *byBefore = -kept_ * gtsam::I_3x3;
    if (byNow) *byNow = gtsam::I_3x3;
    return now - kept_ * before;
  }

 private:
  double kept_;
};

gtsam::Pose3 pose(const TrajectoryPoint& p) {
  return {gtsam::Rot3::RzRyRx(p.rollPitchYaw.x(), p.rollPitchYaw.y(), p.rollPitchYaw.z()), p.position};
}

Vector3d middle(const std::vector<gtsam::Pose3>& path, const Landmark& l) {
  Vector3d sum = Vector3d::Zero();
  for (const auto& s : l.seen) sum += path.at(s.keyframe).transformFrom(s.local);
  return sum / double(l.seen.size());
}

double errorOf(const std::vector<gtsam::Pose3>& path, const Landmark& l, const std::optional<Vector3d>& target) {
  const Vector3d at = middle(path, l);
  if (target)
    return std::hypot(correctsHorizontal(l) ? (at - *target).head<2>().norm() : 0, correctsHeight(l) ? at.z() - target->z() : 0);
  double worst = 0;
  for (const auto& s : l.seen) worst = std::max(worst, (path[s.keyframe].transformFrom(s.local) - at).norm());
  return worst;
}

// Heading and shift, without tilt, that best move `from` onto `to`, using what each landmark corrects.
gtsam::Pose3 levelFit(const std::vector<Vector3d>& from, const std::vector<Vector3d>& to,
                      const std::vector<const Landmark*>& landmarks, bool turns = true) {
  Vector3d a = Vector3d::Zero(), b = a;
  double flat = 0;
  for (std::size_t i = 0; i < from.size(); ++i)
    if (correctsHorizontal(*landmarks[i])) a += from[i], b += to[i], ++flat;
  if (flat > 0) a /= flat, b /= flat;
  double dot = 0, cross = 0;
  for (std::size_t i = 0; i < from.size(); ++i) {
    if (!correctsHorizontal(*landmarks[i])) continue;
    const Vector3d p = from[i] - a, q = to[i] - b;
    dot += p.x() * q.x() + p.y() * q.y();
    cross += p.x() * q.y() - p.y() * q.x();
  }
  const auto turn = gtsam::Rot3::Yaw(turns ? std::atan2(cross, dot) : 0);
  Vector3d shift = b - turn.rotate(a);
  double rise = 0, heights = 0;
  for (std::size_t i = 0; i < from.size(); ++i)
    if (correctsHeight(*landmarks[i])) rise += to[i].z() - from[i].z(), ++heights;
  shift.z() = heights > 0 ? rise / heights : 0;
  return {turn, shift};
}

// kMinimumSpread, as it is said in the map's unit.
const char* oneMeterIn(const Map& map) { return unitOf(map.units, map.epsg).meters == 1 ? "1 m" : "3.28 US ft"; }

double spread(const std::vector<Vector3d>& points) {
  double widest = 0;
  for (const auto& p : points)
    for (const auto& q : points) widest = std::max(widest, (p - q).head<2>().norm());
  return widest;
}

ShapingPoint asItIs(const Landmark& l) { return {l.name, l.surveyed, l.surveyed && l.hasHeight && l.vertical}; }

struct Solution {
  std::vector<gtsam::Pose3> before, after;                                // `before`: only turned and shifted into place
  std::vector<std::pair<const Landmark*, std::optional<Vector3d>>> used;  // with where each should be
  std::optional<Vector3d> origin;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();  // how uncertain the position of `about` is
  std::vector<PathAccuracy> accuracy;                    // if asked for and the path was tied to survey coordinates
  std::vector<std::size_t> rejected;
  double misfit = 0;      // what is left of all contradictions
  bool placing = false;   // the surveyed points alone say where the map is
  bool leveling = false;  // they say how high it is
  bool onlyHeights = false;
};

struct Known {
  std::vector<KnownPosition> positions;
  Vector3d lever = Vector3d::Zero();
};

std::vector<PathAccuracy> accuracyOf(const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& result,
                                     std::size_t keyframes) {
  const gtsam::Marginals marginals(graph, result);
  std::vector<PathAccuracy> out;
  for (std::size_t k = 0; k < keyframes; ++k) {
    const gtsam::Matrix6 c = marginals.marginalCovariance(X(k));  // turn and shift along the sensor's axes
    const Eigen::Matrix3d r = result.at<gtsam::Pose3>(X(k)).rotation().matrix();
    const Eigen::Matrix3d turn = c.topLeftCorner<3, 3>(), shift = r * c.bottomRightCorner<3, 3>() * r.transpose();
    out.push_back({shift.diagonal().cwiseMax(0).cwiseSqrt(),
                   {std::sqrt(turn(0, 0)), std::sqrt(turn(1, 1)), std::sqrt((r * turn * r.transpose())(2, 2))}});
  }
  return out;
}

// How much of the stated accuracy is independent from one position to the next: from how unevenly they lie along the path,
// apart from what the scans account for.
double ownShare(const std::vector<KnownPosition>& known, const std::vector<gtsam::Pose3>& path, const Vector3d& lever) {
  std::vector<double> uneven, scans;
  const auto off = [&](std::size_t i) -> Vector3d {  // not an expression that refers to temporaries
    return known[i].position - path[known[i].keyframe].transformFrom(gtsam::Point3(lever + known[i].moved));
  };
  for (std::size_t i = 1; i + 1 < known.size(); ++i) {
    const auto &a = known[i - 1], &b = known[i], &c = known[i + 1];
    if (c.time - a.time > kWander / 3) continue;
    const double part = (b.time - a.time) / (c.time - a.time);
    const Vector3d d = (off(i) - (1 - part) * off(i - 1) - part * off(i + 1)).cwiseQuotient(b.sigma);
    for (int k = 0; k < 3; ++k) uneven.push_back(std::abs(d[k]));
    const double length = (path[c.keyframe].translation() - path[a.keyframe].translation()).norm();
    scans.push_back(kStepMeters * std::sqrt(length / 4) / b.sigma.mean());
  }
  if (uneven.size() < 30) return kOwnShare;
  const auto middle = [](std::vector<double>& v) {
    std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end());
    return v[v.size() / 2];
  };
  const double all = 1.4826 * middle(uneven), some = middle(scans);
  return std::clamp(std::sqrt(std::max(0.0, all * all - some * some) / 1.5), kOwnShare, 1.0);
}

Solution solveHere(const Map& map, const Sighting* about, const Known& known, bool wantAccuracy) {
  if (map.sizes.empty() || map.sizes.size() != map.trajectory.size())
    throw std::runtime_error("this map does not record which scan each point came from; process the bag again to adjust it");

  std::vector<const Landmark*> surveyed, used;
  std::vector<Vector3d> targets, flat;  // flat: those that count horizontally
  bool anyHeight = false;
  for (const auto& l : map.landmarks)
    if (!l.seen.empty() && (correctsHorizontal(l) || correctsHeight(l))) {
      surveyed.push_back(&l);
      targets.push_back(*l.surveyed);
      if (correctsHorizontal(l)) flat.push_back(*l.surveyed);
      anyHeight = anyHeight || correctsHeight(l);
    }
  const bool placing = flat.size() >= 2 && spread(flat) > kMinimumSpread;
  // A map that is placed already can have only its heights corrected.
  const bool onlyHeights = map.origin && known.positions.empty() && flat.empty() && anyHeight;
  // And if it is, as it always is for known positions, those can do with a single point.
  const bool bySurvey = placing || onlyHeights || (map.origin && !known.positions.empty() && !surveyed.empty());
  for (const auto& l : map.landmarks)
    if (!l.check && (l.seen.size() >= 2 || (bySurvey && l.surveyed && !l.seen.empty()))) used.push_back(&l);
  if (used.empty() && known.positions.empty())
    throw std::runtime_error(
        flat.size() >= 2 ? std::string("the surveyed landmarks must be more than ") + oneMeterIn(map) + " apart horizontally"
        : surveyed.size() > flat.size() && surveyed.size() >= 2
            ? "heights alone do not say where the map is: let at least two landmarks correct it horizontally "
              "(H) too"
            : "Adjust needs at least two landmarks that are placed in the map and have surveyed "
              "coordinates, or one landmark seen twice");

  Solution out;
  out.placing = placing;
  out.leveling = bySurvey && anyHeight;
  out.onlyHeights = onlyHeights;
  out.origin = map.origin;
  auto& path = out.before;
  for (const auto& p : map.unadjusted.empty() ? map.trajectory : map.unadjusted) path.push_back(pose(p));
  if (bySurvey) {
    if (!out.origin) {
      Vector3d nearby(flat[0].x(), flat[0].y(), 0);
      for (std::size_t i = targets.size(); i-- > 0;)
        if (correctsHeight(*surveyed[i])) nearby.z() = targets[i].z();
      out.origin = chooseOrigin(nearby);
    }
    std::vector<Vector3d> from;
    for (std::size_t i = 0; i < surveyed.size(); ++i) {
      targets[i] -= *out.origin;
      from.push_back(middle(path, *surveyed[i]));
    }
    auto fit = levelFit(from, targets, surveyed);
    if (map.origin && map.epsg != 0)
      if (const double off = (fit * path[0].translation() - path[0].translation()).head<2>().norm(); off > kSameSystem)
        throw std::runtime_error("the control points are " + std::to_string(std::lround(off / 1000)) +
                                 " km from where GPS put the map: their coordinates are in another system");
    if (!placing && !onlyHeights) fit = gtsam::Pose3();  // the known positions say better which way it points
    for (auto& p : path) p = fit * p;
  }
  const auto target = [&](const Landmark& l) -> std::optional<Vector3d> {
    if (!bySurvey || !l.surveyed) return std::nullopt;
    return *l.surveyed - *out.origin;
  };

  using gtsam::noiseModel::Diagonal, gtsam::noiseModel::Isotropic;
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values start;
  gtsam::Vector6 hold = gtsam::Vector6::Constant(1e-4);
  const bool tied = bySurvey || !known.positions.empty();
  if (tied)
    hold << kLevelRadians, kLevelRadians, 10, 1e3, 1e3, anyHeight || !known.positions.empty() ? 1e3 : 1e-4;  // they place it
  if (onlyHeights) hold.segment<3>(2).setConstant(1e-4);  // heading, x and y: not they
  graph.addPrior(X(0), path[0], Diagonal::Sigmas(hold));
  for (std::size_t k = 0; k < path.size(); ++k) {
    start.insert(X(k), path[k]);
    if (k == 0) continue;
    const auto step = path[k - 1].between(path[k]);
    const double length = std::sqrt(step.translation().norm() + gtsam::Rot3::Logmap(step.rotation()).norm() + kStepLeast);
    const gtsam::Vector6 sigmas =
        (gtsam::Vector6() << Vector3d::Constant(kStepRadians * length), Vector3d::Constant(kStepMeters * length)).finished();
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(k - 1), X(k), step, Diagonal::Sigmas(sigmas));
  }
  for (std::size_t i = 0; i < used.size(); ++i) {
    const auto goal = target(*used[i]);
    Vector3d at = goal ? *goal : middle(path, *used[i]);
    const Vector3d now = middle(path, *used[i]);
    if (goal && !correctsHorizontal(*used[i])) at.head<2>() = now.head<2>();
    if (goal && !correctsHeight(*used[i])) at.z() = now.z();
    start.insert<gtsam::Point3>(L(i), at);
    // For what is not to be corrected, 10 m says next to nothing. GTSAM refuses to solve with much more: over 4096 times
    // the others.
    const double plan = correctsHorizontal(*used[i]) ? kSurveyMeters : 10, height = correctsHeight(*used[i]) ? kSurveyMeters : 10;
    const Vector3d sigmas(plan, plan, height);
    if (goal) graph.addPrior<gtsam::Point3>(L(i), at, Diagonal::Sigmas(sigmas));
    for (const auto& s : used[i]->seen)
      graph.addExpressionFactor<gtsam::Point3>(Isotropic::Sigma(3, kSightingMeters), s.local,
                                               gtsam::transformTo(gtsam::Pose3_(X(s.keyframe)), gtsam::Point3_(L(i))));
  }

  const auto& positions = known.positions;
  for (std::size_t i = 0; i < positions.size(); ++i) {
    start.insert<ErrorState>(E(i), ErrorState::Zero());
    const double kept = i > 0 ? std::exp(-std::abs(positions[i].time - positions[i - 1].time) / kWander) : 0;
    if (kept > 1e-6 && kept < 1)
      graph.emplace_shared<WanderFactor>(E(i - 1), E(i), kept);
    else
      graph.addPrior<ErrorState>(E(i), ErrorState::Zero(), Isotropic::Sigma(3, 1));
  }

  try {
    const double share = ownShare(positions, path, known.lever);
    const auto own = Isotropic::Sigma(3, share);
    const auto misfit = [&](const gtsam::Values& at, std::size_t i) {  // in standard deviations of `own`
      const KnownPositionFactor f(X(positions[i].keyframe), E(i), positions[i], known.lever, own);
      return f.whitenedError(at).norm();
    };
    // Which positions are wrong only shows once the path is close to the good ones, but a path that has already bent to
    // a wrong one hides it. So all are trusted little at first, which keeps the shape, and more in each round.
    double loose = 1;
    if (!positions.empty()) {
      std::vector<double> off;
      for (std::size_t i = 0; i < positions.size(); ++i) off.push_back(misfit(start, i));
      std::nth_element(off.begin(), off.begin() + long(off.size() * 9 / 10), off.end());
      loose = std::max(1.0, off[off.size() * 9 / 10] / kOutlier * 2);
    }
    const auto graphOf = [&](double trust, std::size_t from = 0, std::size_t to = 0) {  // without positions `from` to `to`
      gtsam::NonlinearFactorGraph whole = graph;
      const auto robust = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::GemanMcClure::Create(kOutlier),
                                                            Isotropic::Sigma(3, share * trust));
      for (std::size_t i = 0; i < positions.size(); ++i)
        if (i < from || i >= to)
          whole.emplace_shared<KnownPositionFactor>(X(positions[i].keyframe), E(i), positions[i], known.lever, robust);
      return whole;
    };
    const auto solved = [](const gtsam::NonlinearFactorGraph& g, const gtsam::Values& from) {
      return gtsam::LevenbergMarquardtOptimizer(g, from).optimize();
    };
    gtsam::Values result = start;
    for (; loose > 1; loose /= 2) result = solved(graphOf(loose), result);
    const gtsam::NonlinearFactorGraph whole = graphOf(1);
    result = solved(whole, result);

    // A few wrong positions in a row may still hold the path, with those around them given up on both sides. So see
    // whether everything fits better without them, starting with the shortest such run.
    for (int tries = 0, found = 1; found && tries < 20;) {
      found = 0;
      std::vector<std::pair<std::size_t, std::size_t>> runs;
      for (std::size_t i = 0; i < positions.size();) {
        const std::size_t from = i;
        while (i < positions.size() && misfit(result, i) <= kOutlier) ++i;
        if (i > from && i - from < positions.size() / 3) runs.emplace_back(from, i);
        while (i < positions.size() && misfit(result, i) > kOutlier) ++i;
      }
      std::sort(runs.begin(), runs.end(), [](const auto& a, const auto& b) { return a.second - a.first < b.second - b.first; });
      const double cost = whole.error(result);
      for (const auto& [from, to] : runs) {
        if (found || tries == 20) break;
        ++tries;
        auto other = solved(whole, solved(graphOf(1, from, to), result));
        if (whole.error(other) < cost - 1) result = std::move(other), found = 1;
      }
    }
    out.misfit = whole.error(result);
    for (std::size_t i = 0; i < positions.size(); ++i)
      if (misfit(result, i) > kOutlier) out.rejected.push_back(positions[i].keyframe);
    if (wantAccuracy && tied && !onlyHeights) out.accuracy = accuracyOf(whole, result, path.size());
    if (!anyHeight && known.positions.empty())
      for (auto& a : out.accuracy) a.position.z() = 0;  // nothing measured it: `hold` just keeps it where it was
    for (std::size_t k = 0; k < path.size(); ++k) out.after.push_back(result.at<gtsam::Pose3>(X(k)));
    if (about) {
      gtsam::Matrix36 byPose;
      out.after.at(about->keyframe).transformFrom(about->local, byPose);
      out.covariance = byPose * gtsam::Marginals(graph, result).marginalCovariance(X(about->keyframe)) * byPose.transpose() +
                       Eigen::Matrix3d::Identity() * (kSightingMeters * kSightingMeters + kSurveyMeters * kSurveyMeters);
    }
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("the map could not be adjusted: ") + e.what());
  }

  for (const auto* l : used) out.used.emplace_back(l, target(*l));
  return out;
}

Solution solve(const Map& map, const Sighting* about = nullptr, const Known& known = {}, bool wantAccuracy = false) {
  Solution out;
  withBigStack([&] { out = solveHere(map, about, known, wantAccuracy); });
  return out;
}

}  // namespace

std::optional<GlobalTest> globalTest(const Map& map) {
  if (map.unadjusted.empty() || map.unadjusted.size() != map.trajectory.size() || map.history.movedWhole) return std::nullopt;
  Solution s;
  try {
    s = solve(map);
  } catch (const std::exception&) {
    return std::nullopt;
  }
  constexpr double kSame = 0.002;  // meters
  for (std::size_t k = 0; k < s.after.size(); ++k)
    if ((s.after[k].translation() - map.trajectory[k].position).norm() > kSame) return std::nullopt;
  // The steps along the path and the level say as much as there are positions to find. What is left: three numbers of each
  // sighting and of each surveyed point, less those of the landmark itself and of the place of the map.
  int redundancy = 0;
  for (const auto& [l, target] : s.used) {
    redundancy += 3 * (int(l->seen.size()) - 1);
    if (target) redundancy += (correctsHorizontal(*l) ? 2 : 0) + (correctsHeight(*l) ? 1 : 0);
  }
  redundancy -= (s.placing ? 3 : 0) + (s.leveling ? 1 : 0);
  if (redundancy < 1) return std::nullopt;
  const boost::math::chi_squared expected(redundancy);
  return GlobalTest{2 * s.misfit, redundancy, boost::math::quantile(expected, 0.025), boost::math::quantile(expected, 0.975)};
}

std::optional<Eigen::Isometry3d> surveyPlacement(const Map& map) {
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  if (map.origin) {
    out.translation() = *map.origin;
    return out;
  }
  std::vector<gtsam::Pose3> path;
  for (const auto& p : map.trajectory) path.push_back(pose(p));
  std::vector<const Landmark*> used;
  std::vector<Vector3d> from, to, flat;
  for (const auto& l : map.landmarks) {
    if (l.seen.empty() || !(correctsHorizontal(l) || correctsHeight(l))) continue;
    used.push_back(&l), from.push_back(middle(path, l)), to.push_back(*l.surveyed);
    if (correctsHorizontal(l)) flat.push_back(*l.surveyed);
  }
  if (flat.size() < 2 || spread(flat) <= kMinimumSpread) return std::nullopt;
  const auto fit = levelFit(from, to, used);
  out.linear() = fit.rotation().matrix();
  out.translation() = fit.translation();
  return out;
}

Adjustment adjust(const Map& map) { return adjust(map, {}, Vector3d::Zero()); }

Adjustment adjust(const Map& map, const std::vector<KnownPosition>& known, const Vector3d& lever) {
  if (!known.empty() && !map.origin) throw std::runtime_error("the map has no survey coordinates yet");
  for (const auto& p : known)
    if (p.keyframe >= map.trajectory.size() || !(p.sigma.array() > 0).all() || !p.position.allFinite())
      throw std::runtime_error("a known position is not usable");
  const Solution s = solve(map, nullptr, {known, lever}, true);
  const auto &path = s.before, &solved = s.after;
  Adjustment out{map, {}, 0, known.size(), s.rejected};
  out.map.accuracy = s.accuracy;
  out.map.origin = s.origin;
  out.map.unadjusted = map.trajectory;  // for the times
  for (std::size_t k = 0; k < path.size(); ++k) {
    out.map.unadjusted[k].position = path[k].translation();
    out.map.unadjusted[k].rollPitchYaw = path[k].rotation().rpy();
  }
  for (const auto& [l, target] : s.used) out.errors.push_back({l->name, errorOf(path, *l, target), errorOf(solved, *l, target)});
  for (std::size_t i = 0; i < map.landmarks.size(); ++i)
    out.map.landmarks[i].used =
        std::any_of(s.used.begin(), s.used.end(), [&](const auto& u) { return u.first == &map.landmarks[i]; });
  auto& history = out.map.history;
  history.movedWhole = false;
  if (map.unadjusted.empty()) {  // so this starts from what the last Adjust made
    const auto add = [&](const ShapingPoint& p) {
      if (std::none_of(history.landmarks.begin(), history.landmarks.end(), [&](const auto& o) { return o.name == p.name; }))
        history.landmarks.push_back(p);
    };
    for (const auto& p : history.lastAdjust) add(p);
    for (const auto& l : map.landmarks)
      if (l.used) add(asItIs(l));
  }
  if (s.placing) history.placed = false;
  if (s.placing || s.onlyHeights || !known.empty()) history.leveledBy.clear();
  if (s.onlyHeights)
    for (const auto& [l, target] : s.used)
      if (target) history.leveledBy.push_back(asItIs(*l));
  if (s.placing || !known.empty()) {
    history.placedBy.clear();
    for (const auto& [l, target] : s.used)
      if (target) history.placedBy.push_back(asItIs(*l));
  }
  history.lastAdjust.clear();
  for (const auto& u : s.used) history.lastAdjust.push_back(asItIs(*u.first));
  std::vector<Eigen::Isometry3d> moves;
  for (std::size_t k = 0; k < solved.size(); ++k) {
    out.largestMove = std::max(out.largestMove, (solved[k].translation() - path[k].translation()).norm());
    auto& p = out.map.trajectory[k];
    p.position = solved[k].translation();
    p.rollPitchYaw = solved[k].rotation().rpy();
    moves.push_back(p.transform() * map.trajectory[k].transform().inverse());
  }
  movePoints(out.map, moves);
  noteBent(out.map, map.trajectory);
  if (!known.empty()) out.map.unadjusted.clear();
  return out;
}

WholeMove moveToControl(const Map& map) {
  std::vector<const Landmark*> control;
  std::vector<gtsam::Pose3> path;
  for (const auto& p : map.trajectory) path.push_back(pose(p));
  std::vector<Vector3d> from, to, flat;  // `flat`: those that say where it is, as seen from above
  Vector3d nearby = Vector3d::Zero();
  bool heights = false;
  for (const auto& l : map.landmarks) {
    if (l.seen.empty() || (!correctsHorizontal(l) && !correctsHeight(l))) continue;
    control.push_back(&l);
    from.push_back(middle(path, l));
    to.push_back(*l.surveyed);
    if (correctsHorizontal(l)) {
      if (flat.empty()) nearby.head<2>() = to.back().head<2>();
      flat.push_back(to.back());
    }
    if (correctsHeight(l) && !heights) nearby.z() = to.back().z(), heights = true;
  }
  if (control.empty())
    throw std::runtime_error(
        "moving the map onto control needs surveyed points that are placed in the map and have H or V ticked");
  WholeMove out{map, {}};
  out.turned = flat.size() >= 2 && spread(flat) > kMinimumSpread;
  if (!map.origin && !out.turned)
    throw std::runtime_error(
        std::string("the map is not in survey coordinates yet, so moving it takes at least two control points that correct it "
                    "horizontally (H) and are more than ") +
        oneMeterIn(map) + " apart");

  const auto fitTo = [&](const Vector3d& origin) {
    std::vector<Vector3d> targets = to;
    for (auto& t : targets) t -= origin;
    return levelFit(from, targets, control, out.turned);
  };
  Vector3d origin = map.origin ? *map.origin : chooseOrigin(nearby);
  gtsam::Pose3 fit = fitTo(origin);
  if (map.origin) {
    const double off = (fit * from[0] - from[0]).head<2>().norm();
    if (off > kSameSystem && map.epsg != 0)
      throw std::runtime_error("the control points are " + std::to_string(std::lround(off / 1000)) +
                               " km from where the map is: their coordinates are in another system");
    if (off > kSameSystem) origin = chooseOrigin(nearby), fit = fitTo(origin);
  }
  out.turn = fit.rotation().yaw();

  const Eigen::Isometry3d move(fit.matrix());
  for (auto* positions : {&out.map.trajectory, &out.map.unadjusted})
    for (auto& p : *positions) {
      p.position = move * p.position;
      p.rollPitchYaw.z() = std::remainder(p.rollPitchYaw.z() + out.turn, 2 * M_PI);
    }
  out.map.cloud.reset(new MapCloud(*map.cloud));
#pragma omp parallel for
  for (std::ptrdiff_t i = 0; i < std::ptrdiff_t(out.map.cloud->size()); ++i) {  // signed for MSVC's OpenMP 2.0
    auto& p = (*out.map.cloud)[std::size_t(i)];
    p.getVector3fMap() = (move * p.getVector3fMap().cast<double>()).cast<float>();
  }
  out.map.origin = origin;
  out.map.accuracy.clear();  // that was of where it was before

  // Whatever gave the parts that the points do not correct still does.
  auto& history = out.map.history;
  std::vector<ShapingPoint> before = history.leveledBy;
  if (before.empty())
    std::copy_if(history.placedBy.begin(), history.placedBy.end(), std::back_inserter(before),
                 [](const ShapingPoint& p) { return p.hasHeight; });
  history.leveledBy = heights ? std::vector<ShapingPoint>{} : before;
  if (out.turned) history.placed = false, history.placedBy.clear();
  for (auto& p : history.placedBy) p.hasHeight = false;  // they still say which way it points
  for (const auto* l : control) {
    if (!correctsHorizontal(*l)) {
      history.leveledBy.push_back(asItIs(*l));
      continue;
    }
    auto& placers = history.placedBy;
    placers.erase(std::remove_if(placers.begin(), placers.end(), [&](const auto& p) { return p.name == l->name; }),
                  placers.end());
    placers.push_back(asItIs(*l));
  }
  history.movedWhole = true;

  for (const auto& l : map.landmarks)
    if (const auto after = surveyOffset(out.map, l))
      out.points.push_back({l.name, surveyOffset(map, l), *after, correctsHorizontal(l), correctsHeight(l)});
  Vector3d middleFrom = Vector3d::Zero();
  double squares = 0, farthest = 0;
  for (const auto& p : from) middleFrom += p / double(from.size());
  if (map.origin) out.shift = move * middleFrom + origin - middleFrom - *map.origin;
  if (out.turned) {
    Vector3d center = Vector3d::Zero();
    for (const auto& p : flat) center += p / double(flat.size());
    for (const auto& p : flat) squares += (p - center).head<2>().squaredNorm();
    for (const auto& p : out.map.trajectory) farthest = std::max(farthest, (p.position + origin - center).head<2>().norm());
    out.farEnd = kSightingMeters * farthest / std::sqrt(squares);
  }
  return out;
}

std::optional<Doubt> doubtfulPoint(const Map& map) {
  constexpr double kNoticeable = 0.1, kUnlikely = 3;  // meters; times the expected error
  std::vector<const Landmark*> placed;
  for (const auto& l : map.landmarks)
    if (!l.seen.empty() && (correctsHorizontal(l) || correctsHeight(l))) placed.push_back(&l);
  if (placed.size() < 4) return std::nullopt;

  struct Miss {
    double distance = 0, expected = 0, surprise = 0, left = std::numeric_limits<double>::infinity();
  };
  std::vector<Miss> misses(placed.size());
#pragma omp parallel for schedule(dynamic)
  for (std::ptrdiff_t i = 0; i < std::ptrdiff_t(placed.size()); ++i) {  // signed for MSVC's OpenMP 2.0
    const Landmark& l = *placed[std::size_t(i)];
    Map without = map;  // the points are shared, not copied
    without.landmarks[std::size_t(&l - map.landmarks.data())].surveyed.reset();
    try {
      const Solution s = solve(without, &l.seen[0]);
      // Only what the others say too: without a height among them, theirs is just where the path was.
      const bool plan = s.placing && correctsHorizontal(l), height = s.leveling && correctsHeight(l);
      if (!plan && !height) continue;
      const int first = plan ? 0 : 2, axes = (plan ? 2 : 0) + (height ? 1 : 0);
      const Eigen::VectorXd off = (middle(s.after, l) - (*l.surveyed - s.origin.value())).segment(first, axes);
      const Eigen::MatrixXd spread = s.covariance.block(first, first, axes, axes);
      const double surprise = std::sqrt(off.dot(spread.ldlt().solve(off)));
      misses[std::size_t(i)] = {off.norm(), off.norm() / std::max(surprise, 1e-9), surprise,
                                s.misfit};  // expected: in the direction it is off
    } catch (const std::exception&) {
      // The others alone cannot place the map, so they say nothing about this one.
    }
  }
  // Without the wrong one all others fit. For small errors that is also the most surprising one, but a point that is far off
  // bends the path so much that its neighbors can seem more surprising still.
  const auto worst = std::min_element(misses.begin(), misses.end(), [](const Miss& a, const Miss& b) { return a.left < b.left; });
  if (worst->distance < kNoticeable || worst->surprise < kUnlikely) return std::nullopt;
  return Doubt{placed[std::size_t(worst - misses.begin())]->name, worst->distance, worst->expected};
}

std::string describe(const Adjustment& a) {
  const LengthUnit u = unitOf(a.map.units, a.map.epsg);
  std::string out = "Adjusted by least squares from the path before the last Adjust. The path moved by at most " +
                    format("%.4f %s from there", a.largestMove / u.meters, u.label) + ". Errors in " + u.name +
                    ", before with the map only placed, and after:";
  for (const auto& e : a.errors) {
    const auto l =
        std::find_if(a.map.landmarks.begin(), a.map.landmarks.end(), [&](const Landmark& x) { return x.name == e.name; });
    out += " " + e.name + " (" +
           (l == a.map.landmarks.end() ? ""
            : l->surveyed              ? useOf(*l)
                                       : "tie") +
           format(") %.4f, %.4f;", e.before / u.meters, e.after / u.meters);
  }
  return out;
}

std::string describe(const WholeMove& m) {
  const LengthUnit u = unitOf(m.map.units, m.map.epsg);
  std::string out = "The whole map was put onto its control points without bending it";
  if (std::any_of(m.points.begin(), m.points.end(), [](const auto& p) { return p.before.has_value(); }))
    out += format(": shifted by %+.4f, %+.4f, height %+.4f %s, turned by %+.5f degrees", m.shift.x() / u.meters,
                  m.shift.y() / u.meters, m.shift.z() / u.meters, u.label, m.turn * 180 / M_PI);
  out += std::string(". Left, map minus survey in ") + u.name + ":";
  for (const auto& p : m.points)
    out += " " + p.name + (p.horizontal || p.height ? "" : " (check)") +
           format(" %+.4f, %+.4f, %+.4f;", p.after.x() / u.meters, p.after.y() / u.meters, p.after.z() / u.meters);
  return out;
}

}  // namespace lio_sam_offline
