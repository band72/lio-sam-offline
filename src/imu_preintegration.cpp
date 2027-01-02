#include "lio_sam_offline/imu_preintegration.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/GPSFactor.h>  // for Windows: the base class it shares comes from gtsam.dll
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <deque>
#include <utility>

namespace lio_sam_offline {
namespace {

using gtsam::symbol_shorthand::B;  // IMU bias
using gtsam::symbol_shorthand::V;  // velocity
using gtsam::symbol_shorthand::X;  // IMU pose
using Bias = gtsam::imuBias::ConstantBias;
using Noise = gtsam::SharedNoiseModel;

constexpr int kRestartAfter = 100;  // corrections before the graph is restarted, to stay fast
constexpr int kTrustUntil = 30;     // early corrections are never treated as degenerate

gtsam::Vector6 rotationThenTranslation(double rotation, double translation) {
  return (gtsam::Vector6() << gtsam::Vector3::Constant(rotation), gtsam::Vector3::Constant(translation)).finished();
}

boost::shared_ptr<gtsam::PreintegrationParams> parameters(const Config& c) {
  auto p = gtsam::PreintegrationParams::MakeSharedU(c.imuGravity);
  p->accelerometerCovariance = gtsam::I_3x3 * std::pow(c.imuAccNoise, 2);
  p->gyroscopeCovariance = gtsam::I_3x3 * std::pow(c.imuGyrNoise, 2);
  p->integrationCovariance = gtsam::I_3x3 * std::pow(1e-4, 2);
  return p;
}

}  // namespace

struct ImuPreintegration::Impl {
  explicit Impl(const Config& c)
      : lidarToImu(gtsam::Rot3(), c.extrinsicTrans), imuToLidar(gtsam::Rot3(), -c.extrinsicTrans),
        biasDrift(rotationThenTranslation(c.imuAccBiasN, c.imuGyrBiasN)), sinceCorrection(parameters(c)) {}

  // Only translations: samples are already rotated into the lidar frame.
  const gtsam::Pose3 lidarToImu, imuToLidar;
  const gtsam::Vector6 biasDrift;

  const Noise priorPose = gtsam::noiseModel::Isotropic::Sigma(6, 1e-2);
  const Noise priorVelocity = gtsam::noiseModel::Isotropic::Sigma(3, 1e-2);
  const Noise priorBias = gtsam::noiseModel::Isotropic::Sigma(6, 1e-4);
  const Noise lidarNoise = gtsam::noiseModel::Diagonal::Sigmas(rotationThenTranslation(0.05, 0.1));
  const Noise degenerateNoise = gtsam::noiseModel::Isotropic::Sigma(6, 1);

  gtsam::PreintegratedImuMeasurements sinceCorrection;
  gtsam::ISAM2 optimizer;
  std::deque<ImuSample> imu;           // samples at or after the last correction
  std::optional<std::int64_t> lastNs;  // the last sample before them

  int key = 0;  // 0: not started
  bool ready = false;
  gtsam::NavState state;
  Bias bias;

  static void integrate(gtsam::PreintegratedImuMeasurements& into, const ImuSample& s, std::optional<std::int64_t>& last) {
    double dt = last ? double(s.stampNs - *last) / 1e9 : 0;
    if (dt <= 0) dt = 1.0 / 500;
    into.integrateMeasurement(s.linearAcceleration, s.angularVelocity, dt);
    last = s.stampNs;
  }

  void startGraph(const Noise& pose, const Noise& velocity, const Noise& biasNoise) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 1;
    optimizer = gtsam::ISAM2(params);
    gtsam::NonlinearFactorGraph factors;
    factors.addPrior(X(0), state.pose(), pose);
    factors.addPrior(V(0), gtsam::Vector3(state.v()), velocity);
    factors.addPrior(B(0), bias, biasNoise);
    optimizer.update(factors, values(0, state));
    key = 1;
  }

  gtsam::Values values(int at, const gtsam::NavState& s) const {
    gtsam::Values v;
    v.insert(X(at), s.pose());
    v.insert(V(at), gtsam::Vector3(s.v()));
    v.insert(B(at), bias);
    return v;
  }

  void start(std::int64_t stampNs, const gtsam::Pose3& imuPose) {
    while (!imu.empty() && imu.front().stampNs < stampNs) {
      lastNs = imu.front().stampNs;
      imu.pop_front();
    }
    state = gtsam::NavState(imuPose, gtsam::Vector3::Zero());
    bias = Bias();
    sinceCorrection.resetIntegrationAndSetBias(bias);
    startGraph(priorPose, priorVelocity, priorBias);
  }

  void restartGraph() {
    Noise pose = priorPose, velocity = priorVelocity, biasNoise = priorBias;
    try {
      const auto known = [&](gtsam::Key k) { return gtsam::noiseModel::Gaussian::Covariance(optimizer.marginalCovariance(k)); };
      const Noise p = known(X(key - 1)), v = known(V(key - 1)), b = known(B(key - 1));
      pose = p, velocity = v, biasNoise = b;
    } catch (const std::exception&) {
      // Keep the default priors: only the certainty is lost, not the state.
    }
    startGraph(pose, velocity, biasNoise);
  }

  // Throws if the optimizer cannot solve the graph.
  void advance(std::int64_t stampNs, const gtsam::Pose3& imuPose, bool degenerate) {
    // Integrates nothing if IMU data has a gap here; the lidar pose alone then carries the state.
    while (!imu.empty() && imu.front().stampNs < stampNs) {
      integrate(sinceCorrection, imu.front(), lastNs);
      imu.pop_front();
    }
    gtsam::NonlinearFactorGraph factors;
    factors.emplace_shared<gtsam::ImuFactor>(X(key - 1), V(key - 1), X(key), V(key), B(key - 1), sinceCorrection);
    factors.emplace_shared<gtsam::BetweenFactor<Bias>>(
        B(key - 1), B(key), Bias(), gtsam::noiseModel::Diagonal::Sigmas(std::sqrt(sinceCorrection.deltaTij()) * biasDrift));
    factors.addPrior(X(key), imuPose, degenerate ? degenerateNoise : lidarNoise);
    optimizer.update(factors, values(key, sinceCorrection.predict(state, bias)));
    optimizer.update();
    const gtsam::Values result = optimizer.calculateEstimate();
    state = gtsam::NavState(result.at<gtsam::Pose3>(X(key)), result.at<gtsam::Vector3>(V(key)));
    bias = result.at<Bias>(B(key));
    sinceCorrection.resetIntegrationAndSetBias(bias);
    ++key;
  }

  // The lidar at the first IMU sample at or after `stampNs`, and when that is.
  std::optional<std::pair<gtsam::Pose3, std::int64_t>> lidarAt(std::int64_t stampNs) const {
    if (!ready || imu.empty() || imu.back().stampNs < stampNs) return std::nullopt;
    gtsam::PreintegratedImuMeasurements ahead = sinceCorrection;  // empty, with the current bias
    auto last = lastNs;
    for (const auto& sample : imu) {
      integrate(ahead, sample, last);
      if (sample.stampNs >= stampNs) break;
    }
    return std::pair(ahead.predict(state, bias).pose() * imuToLidar, *last);
  }

  std::string restart;  // why the estimate was last started again, until taken

  bool plausible() const { return state.v().norm() <= 100 && bias.accelerometer().norm() <= 1 && bias.gyroscope().norm() <= 1; }
};

ImuPreintegration::ImuPreintegration(const Config& config) : impl_(std::make_unique<Impl>(config)) {}
ImuPreintegration::~ImuPreintegration() = default;

void ImuPreintegration::addImu(const ImuSample& sample) { impl_->imu.push_back(sample); }

void ImuPreintegration::correct(std::int64_t stampNs, const Pose& lidarPose, bool degenerate) {
  auto& s = *impl_;
  if (s.imu.empty()) return;
  const gtsam::Pose3 imuPose = gtsam::Pose3(gtsam::Rot3::RzRyRx(lidarPose.roll, lidarPose.pitch, lidarPose.yaw),
                                            gtsam::Point3(lidarPose.x, lidarPose.y, lidarPose.z)) *
                               s.lidarToImu;
  if (s.key == 0) return s.start(stampNs, imuPose);

  if (s.key < kTrustUntil) degenerate = false;
  s.ready = false;
  try {
    if (s.key == kRestartAfter) s.restartGraph();
    s.advance(stampNs, imuPose, degenerate);
    s.ready = s.plausible();
    if (!s.ready)
      s.restart = "implausible estimate: speed " + std::to_string(s.state.v().norm()) + " m/s, accelerometer bias " +
                  std::to_string(s.bias.accelerometer().norm()) + ", gyroscope bias " + std::to_string(s.bias.gyroscope().norm());
  } catch (const std::exception& e) {
    s.restart = std::string("the solver failed: ") + e.what();
  }
  if (!s.ready) s.key = 0;  // start again from the next correction
}

std::string ImuPreintegration::takeRestart() { return std::exchange(impl_->restart, {}); }

std::optional<Pose> ImuPreintegration::predict(std::int64_t stampNs) {
  const auto at = impl_->lidarAt(stampNs);
  if (!at) return std::nullopt;
  const gtsam::Pose3& lidar = at->first;
  const gtsam::Vector3 angles = lidar.rotation().rpy();
  return Pose{float(angles.x()), float(angles.y()), float(angles.z()), float(lidar.x()), float(lidar.y()), float(lidar.z())};
}

std::optional<Eigen::Vector3f> ImuPreintegration::velocity(std::int64_t fromNs, std::int64_t toNs) {
  const auto from = impl_->lidarAt(fromNs), to = impl_->lidarAt(toNs);
  if (!from || !to || to->second <= from->second) return std::nullopt;
  // Over the time between the samples used, which are up to one sample later than asked for.
  const gtsam::Point3 traveled = from->first.transformTo(to->first.translation());
  return (traveled / (double(to->second - from->second) / 1e9)).cast<float>();
}

}  // namespace lio_sam_offline
