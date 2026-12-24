#include "lio_sam_offline/adjustment.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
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
  if (target) return (at - *target).norm();
  double worst = 0;
  for (const auto& s : l.seen) worst = std::max(worst, (path[s.keyframe].transformFrom(s.local) - at).norm());
  return worst;
}

// Heading and shift, without tilt, that best move `from` onto `to`.
gtsam::Pose3 levelFit(const std::vector<Vector3d>& from, const std::vector<Vector3d>& to) {
  Vector3d a = Vector3d::Zero(), b = a;
  for (std::size_t i = 0; i < from.size(); ++i) a += from[i] / double(from.size()), b += to[i] / double(to.size());
  double dot = 0, cross = 0;
  for (std::size_t i = 0; i < from.size(); ++i) {
    const Vector3d p = from[i] - a, q = to[i] - b;
    dot += p.x() * q.x() + p.y() * q.y();
    cross += p.x() * q.y() - p.y() * q.x();
  }
  const auto turn = gtsam::Rot3::Yaw(std::atan2(cross, dot));
  return {turn, b - turn.rotate(a)};
}

double spread(const std::vector<Vector3d>& points) {
  double widest = 0;
  for (const auto& p : points)
    for (const auto& q : points) widest = std::max(widest, (p - q).head<2>().norm());
  return widest;
}

// Survey coordinates minus this stay small enough for the map's 32-bit positions.
Vector3d chooseOrigin(const Vector3d& near) {
  if (near.cwiseAbs().maxCoeff() < 10000) return Vector3d::Zero();
  return (near / 100).array().round() * 100;
}

void movePoints(Map& map, const std::vector<Eigen::Isometry3d>& moves) {
  map.cloud.reset(new MapCloud(*map.cloud));
  std::size_t i = 0;
  for (const auto count : {&KeyframeSize::corners, &KeyframeSize::surfaces})
    for (std::size_t k = 0; k < map.sizes.size(); ++k)
      for (std::uint32_t n = 0; n < map.sizes[k].*count; ++n, ++i) {
        auto& p = (*map.cloud)[i];
        p.getVector3fMap() = (moves[k] * p.getVector3fMap().cast<double>()).cast<float>();
      }
}

}  // namespace

Adjustment adjust(const Map& map) {
  if (map.sizes.empty() || map.sizes.size() != map.trajectory.size())
    throw std::runtime_error("this map does not record which scan each point came from; process the bag again to adjust it");

  std::vector<const Landmark*> surveyed, used;
  std::vector<Vector3d> targets;
  for (const auto& l : map.landmarks)
    if (l.surveyed && !l.seen.empty()) surveyed.push_back(&l), targets.push_back(*l.surveyed);
  const bool bySurvey = surveyed.size() >= 2 && spread(targets) > kMinimumSpread;
  for (const auto& l : map.landmarks)
    if (l.seen.size() >= 2 || (bySurvey && l.surveyed && !l.seen.empty())) used.push_back(&l);
  if (used.empty())
    throw std::runtime_error(surveyed.size() >= 2
                                 ? "the surveyed landmarks must be more than 1 m apart horizontally"
                                 : "Adjust needs at least two landmarks that are placed in the map and have surveyed "
                                   "coordinates, or one landmark seen twice");

  Adjustment out{map, {}, 0};
  std::vector<gtsam::Pose3> path;
  for (const auto& p : map.trajectory) path.push_back(pose(p));
  if (bySurvey) {
    if (!out.map.origin) out.map.origin = chooseOrigin(targets[0]);
    std::vector<Vector3d> from;
    for (std::size_t i = 0; i < surveyed.size(); ++i) {
      targets[i] -= *out.map.origin;
      from.push_back(middle(path, *surveyed[i]));
    }
    const auto fit = levelFit(from, targets);
    for (auto& p : path) p = fit * p;
  }
  const auto target = [&](const Landmark& l) -> std::optional<Vector3d> {
    if (!bySurvey || !l.surveyed) return std::nullopt;
    return *l.surveyed - *out.map.origin;
  };

  using gtsam::noiseModel::Diagonal, gtsam::noiseModel::Isotropic;
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values start;
  gtsam::Vector6 hold = gtsam::Vector6::Constant(1e-4);
  if (bySurvey) hold << kLevelRadians, kLevelRadians, 10, 1e3, 1e3, 1e3;  // the landmarks place it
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
    start.insert<gtsam::Point3>(L(i), goal ? *goal : middle(path, *used[i]));
    if (goal) graph.addPrior<gtsam::Point3>(L(i), *goal, Isotropic::Sigma(3, kSurveyMetres));
    for (const auto& s : used[i]->seen)
      graph.addExpressionFactor<gtsam::Point3>(Isotropic::Sigma(3, kSightingMetres), s.local,
                                               gtsam::transformTo(gtsam::Pose3_(X(s.keyframe)), gtsam::Point3_(L(i))));
  }

  std::vector<gtsam::Pose3> solved;
  try {
    const auto result = gtsam::LevenbergMarquardtOptimizer(graph, start).optimize();
    for (std::size_t k = 0; k < path.size(); ++k) solved.push_back(result.at<gtsam::Pose3>(X(k)));
  } catch (const std::exception& e) {
    throw std::runtime_error(std::string("the map could not be adjusted: ") + e.what());
  }

  for (const auto* l : used) out.errors.push_back({l->name, errorOf(path, *l, target(*l)), errorOf(solved, *l, target(*l))});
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

}  // namespace lio_sam_offline
