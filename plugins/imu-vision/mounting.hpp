#pragma once
#include <Eigen/Geometry>
#include <string>

namespace lio_sam_offline {

// How the IMU sits on the lidar, as in the settings file.
struct Mounting {
  Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();   // extrinsicRot: IMU to lidar, so its columns are the IMU's axes
  Eigen::Matrix3d rpy = Eigen::Matrix3d::Identity();   // extrinsicRPY: lidar to the IMU's attitude, so its rows are the axes
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  // extrinsicTrans, meters
  bool hasOrientation = true;                          // if not, `rpy` is not used
};

// Why the matrix cannot be a rotation, or an empty string.
std::string rotationProblem(const Eigen::Matrix3d& m);

// Where a direction in the lidar's axes points: "forward", or "forward, 12° off".
std::string directionOf(const Eigen::Vector3d& v);

// "x forward, y left, z up" for the axes in the columns.
std::string axesInWords(const Eigen::Matrix3d& axes);

// "0.03 m left, 0.04 m down" from the lidar, or "at the lidar". `meters` in one of the unit `label`.
std::string positionInWords(const Eigen::Vector3d& position, double meters = 1, const char* label = "m");

// The angle between the IMU's axes according to `rot` and according to `rpy`, in degrees.
double attitudeDisagreement(const Mounting& m);

// The IMU turned by 90° about its own axis (0 to 2), counter-clockwise as seen from the arrow's tip.
Mounting turned(const Mounting& m, int axis);

}  // namespace lio_sam_offline
