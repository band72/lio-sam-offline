#pragma once
// IMU visual: what the IMU measured, and its rotation on the vehicle solved from it. Standing still, the accelerometer
// reads gravity, so up; pulling away, it reads the push, so forward. The vehicle's axes are the lidar's if the lidar's
// x faces forward and z up.
#include <Eigen/Core>
#include <cstddef>
#include <string>
#include <vector>

#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// The IMU's readings in its own axes, from its first sample.
struct ImuTrace {
  std::vector<double> seconds;
  std::vector<Eigen::Vector3d> acceleration;     // m/s²
  std::vector<Eigen::Vector3d> angularVelocity;  // rad/s
};

// Samples [from, to).
struct ImuStretch {
  std::size_t from = 0, to = 0;
  bool empty() const { return to <= from; }
};

struct SolvedMounting {
  Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();  // extrinsicRot: rows are forward, left and up in the IMU's axes
  Eigen::Matrix3d rpy = Eigen::Matrix3d::Identity();  // extrinsicRPY: its transpose
  double spreadUp = 0, spreadForward = 0;             // degrees: how far single readings stray from the mean direction
  bool canRound = false;                              // both directions within 10° of an axis
  Eigen::Matrix3d roundedRot = Eigen::Matrix3d::Identity();
  double roundingOff = 0;  // degrees between rot and roundedRot
  std::string problem;     // why nothing was solved, or empty
};

// In order of stamp. Acceleration in g is multiplied by `gravity`.
ImuTrace traceOf(std::vector<ImuSample> samples, bool inG, double gravity);
// The first `seconds` of the recording's IMU topic. Throws std::runtime_error if it cannot be read or has no IMU there.
ImuTrace readImuTrace(const std::string& recording, const std::string& topic, bool inG, double gravity, double seconds = 120);

// The earliest calm second with a push after it, else the calmest.
ImuStretch findStill(const ImuTrace& t);
// The first second after `still` with a clear push across gravity (over 0.3 m/s², smoothed), or an empty stretch.
ImuStretch findPullingAway(const ImuTrace& t, const ImuStretch& still);
SolvedMounting solveMounting(const ImuTrace& t, const ImuStretch& still, const ImuStretch& away);

}  // namespace lio_sam_offline
