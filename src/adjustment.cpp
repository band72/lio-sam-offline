#include "lio_sam_offline/adjustment.hpp"

#include "lio_sam_offline/path_edit.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/expressions.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

using Eigen::Vector3d;
using gtsam::symbol_shorthand::L;  // landmark position
using gtsam::symbol_shorthand::X;  // keyframe pose

// How far each measurement is trusted (one standard deviation).
constexpr double kStepMetres = 0.02, kStepRadians = 0.005;  // per square root of a metre travelled
constexpr double kSightingMetres = 0.05;                    // about the spacing of map points
constexpr double kSurveyMetres = 0.01;
constexpr double kLevelRadians = 0.02;  // the first keyframe is levelled by gravity
constexpr double kSameSystem = 1000;    // metres between control points and GPS; more means different systems
constexpr double kMinimumSpread = 1.0;  // metres between surveyed landmarks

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
  if (target) return l.hasHeight ? (at - *target).norm() : (at - *target).head<2>().norm();
  double worst = 0;
  for (const auto& s : l.seen) worst = std::max(worst, (path[s.keyframe].transformFrom(s.local) - at).norm());
  return worst;
}

// Heading and shift, without tilt, that best move `from` onto `to`. Heights only count where `hasHeight`.
gtsam::Pose3 levelFit(const std::vector<Vector3d>& from, const std::vector<Vector3d>& to, const std::vector<bool>& hasHeight) {
  Vector3d a = Vector3d::Zero(), b = a;
  for (std::size_t i = 0; i < from.size(); ++i) a += from[i] / double(from.size()), b += to[i] / double(to.size());
  double dot = 0, cross = 0;
  for (std::size_t i = 0; i < from.size(); ++i) {
    const Vector3d p = from[i] - a, q = to[i] - b;
    dot += p.x() * q.x() + p.y() * q.y();
    cross += p.x() * q.y() - p.y() * q.x();
  }
  const auto turn = gtsam::Rot3::Yaw(std::atan2(cross, dot));
  Vector3d shift = b - turn.rotate(a);
  double rise = 0, heights = 0;
  for (std::size_t i = 0; i < from.size(); ++i)
    if (hasHeight[i]) rise += to[i].z() - from[i].z(), ++heights;
  shift.z() = heights > 0 ? rise / heights : 0;
  return {turn, shift};
}

double spread(const std::vector<Vector3d>& points) {
  double widest = 0;
  for (const auto& p : points)
    for (const auto& q : points) widest = std::max(widest, (p - q).head<2>().norm());
  return widest;
}

struct Solution {
  std::vector<gtsam::Pose3> before, after;                                // `before`: only turned and shifted into place
  std::vector<std::pair<const Landmark*, std::optional<Vector3d>>> used;  // with where each should be
  std::optional<Vector3d> origin;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();  // how uncertain the position of `about` is
};

Solution solve(const Map& map, const Sighting* about = nullptr) {
  if (map.sizes.empty() || map.sizes.size() != map.trajectory.size())
    throw std::runtime_error("this map does not record which scan each point came from; process the bag again to adjust it");

  std::vector<const Landmark*> surveyed, used;
  std::vector<Vector3d> targets;
  std::vector<bool> hasHeight;
  for (const auto& l : map.landmarks)
    if (l.surveyed && !l.check && !l.seen.empty()) {
      surveyed.push_back(&l);
      targets.push_back(*l.surveyed);
      hasHeight.push_back(l.hasHeight);
    }
  const bool bySurvey = surveyed.size() >= 2 && spread(targets) > kMinimumSpread;
  for (const auto& l : map.landmarks)
    if (!l.check && (l.seen.size() >= 2 || (bySurvey && l.surveyed && !l.seen.empty()))) used.push_back(&l);
  if (used.empty())
    throw std::runtime_error(surveyed.size() >= 2
                                 ? "the surveyed landmarks must be more than 1 m apart horizontally"
                                 : "Adjust needs at least two landmarks that are placed in the map and have surveyed "
                                   "coordinates, or one landmark seen twice");

  Solution out;
  out.origin = map.origin;
  auto& path = out.before;
  for (const auto& p : map.unadjusted.empty() ? map.trajectory : map.unadjusted) path.push_back(pose(p));
  if (bySurvey) {
    if (!out.origin) {
      Vector3d nearby = targets[0];
      for (std::size_t i = targets.size(); i-- > 0;)
        if (hasHeight[i]) nearby.z() = targets[i].z();
      out.origin = chooseOrigin(nearby);
    }
    std::vector<Vector3d> from;
    for (std::size_t i = 0; i < surveyed.size(); ++i) {
      targets[i] -= *out.origin;
      from.push_back(middle(path, *surveyed[i]));
    }
    const auto fit = levelFit(from, targets, hasHeight);
    if (map.origin && map.epsg != 0)
      if (const double off = (fit * path[0].translation() - path[0].translation()).head<2>().norm(); off > kSameSystem)
        throw std::runtime_error("the control points are " + std::to_string(std::lround(off / 1000)) +
                                 " km from where GPS put the map: their coordinates are in another system");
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
  const bool anyHeight = std::count(hasHeight.begin(), hasHeight.end(), true) > 0;
  if (bySurvey) hold << kLevelRadians, kLevelRadians, 10, 1e3, 1e3, anyHeight ? 1e3 : 1e-4;  // the landmarks place it
  graph.addPrior(X(0), path[0], Diagonal::Sigmas(hold));
  for (std::size_t k = 0; k < path.size(); ++k) {
    start.insert(X(k), path[k]);
    if (k == 0) continue;
    const auto step = path[k - 1].between(path[k]);
    const double length = std::sqrt(step.translation().norm() + gtsam::Rot3::Logmap(step.rotation()).norm() + 0.05);
    const gtsam::Vector6 sigmas =
        (gtsam::Vector6() << Vector3d::Constant(kStepRadians * length), Vector3d::Constant(kStepMetres * length)).finished();
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(k - 1), X(k), step, Diagonal::Sigmas(sigmas));
  }
  for (std::size_t i = 0; i < used.size(); ++i) {
    const auto goal = target(*used[i]);
    Vector3d at = goal ? *goal : middle(path, *used[i]);
    if (!used[i]->hasHeight) at.z() = middle(path, *used[i]).z();
    start.insert<gtsam::Point3>(L(i), at);
    const Vector3d sigmas(kSurveyMetres, kSurveyMetres, used[i]->hasHeight ? kSurveyMetres : 1e3);
    if (goal) graph.addPrior<gtsam::Point3>(L(i), at, Diagonal::Sigmas(sigmas));
    for (const auto& s : used[i]->seen)
      graph.addExpressionFactor<gtsam::Point3>(Isotropic::Sigma(3, kSightingMetres), s.local,
                                               gtsam::transformTo(gtsam::Pose3_(X(s.keyframe)), gtsam::Point3_(L(i))));
  }

  try {
    const auto result = gtsam::LevenbergMarquardtOptimizer(graph, start).optimize();
    for (std::size_t k = 0; k < path.size(); ++k) out.after.push_back(result.at<gtsam::Pose3>(X(k)));
    if (about) {
      gtsam::Matrix36 byPose;
      out.after.at(about->keyframe).transformFrom(about->local, byPose);
      out.covariance = byPose * gtsam::Marginals(graph, result).marginalCovariance(X(about->keyframe)) * byPose.transpose() +
                       Eigen::Matrix3d::Identity() * (kSightingMetres * kSightingMetres + kSurveyMetres * kSurveyMetres);
    }
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("the map could not be adjusted: ") + e.what());
  }

  for (const auto* l : used) out.used.emplace_back(l, target(*l));
  return out;
}

}  // namespace

Adjustment adjust(const Map& map) {
  const Solution s = solve(map);
  const auto &path = s.before, &solved = s.after;
  Adjustment out{map, {}, 0};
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
  std::vector<Eigen::Isometry3d> moves;
  for (std::size_t k = 0; k < solved.size(); ++k) {
    out.largestMove = std::max(out.largestMove, (solved[k].translation() - path[k].translation()).norm());
    auto& p = out.map.trajectory[k];
    p.position = solved[k].translation();
    p.rollPitchYaw = solved[k].rotation().rpy();
    moves.push_back(p.transform() * map.trajectory[k].transform().inverse());
  }
  movePoints(out.map, moves);
  return out;
}

std::optional<Doubt> doubtfulPoint(const Map& map) {
  constexpr double kNoticeable = 0.1, kUnlikely = 3;  // metres; times the expected error
  std::vector<const Landmark*> placed;
  for (const auto& l : map.landmarks)
    if (l.surveyed && !l.check && !l.seen.empty()) placed.push_back(&l);
  if (placed.size() < 4) return std::nullopt;

  struct Miss {
    double distance = 0, expected = 0, surprise = 0;
  };
  std::vector<Miss> misses(placed.size());
#pragma omp parallel for schedule(dynamic)
  for (std::ptrdiff_t i = 0; i < std::ptrdiff_t(placed.size()); ++i) {  // signed for MSVC's OpenMP 2.0
    const Landmark& l = *placed[std::size_t(i)];
    Map without = map;  // the points are shared, not copied
    without.landmarks[std::size_t(&l - map.landmarks.data())].surveyed.reset();
    try {
      const Solution s = solve(without, &l.seen[0]);
      const int axes = l.hasHeight ? 3 : 2;
      const Eigen::VectorXd off = (middle(s.after, l) - (*l.surveyed - s.origin.value())).head(axes);
      const Eigen::MatrixXd spread = s.covariance.topLeftCorner(axes, axes);
      const double surprise = std::sqrt(off.dot(spread.ldlt().solve(off)));
      misses[std::size_t(i)] = {off.norm(), off.norm() / std::max(surprise, 1e-9),
                                surprise};  // expected: in the direction it is off
    } catch (const std::exception&) {
      // The others alone cannot place the map, so they say nothing about this one.
    }
  }
  const auto worst =
      std::max_element(misses.begin(), misses.end(), [](const Miss& a, const Miss& b) { return a.surprise < b.surprise; });
  if (worst->distance < kNoticeable || worst->surprise < kUnlikely) return std::nullopt;
  return Doubt{placed[std::size_t(worst - misses.begin())]->name, worst->distance, worst->expected};
}

}  // namespace lio_sam_offline
