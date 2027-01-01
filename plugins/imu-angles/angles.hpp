#pragma once
// IMU angles: what the two rotations of the settings say, in the words of LIO-SAM's picture.
#include <Eigen/Core>
#include <string>

namespace lio_sam_offline {

// Where the axes the IMU measures in point, from the columns of extrinsicRot: "IMU x points back; y left; z down".
std::string measuredInWords(const Eigen::Matrix3d& rot);

// Which of the lidar's turns each of the IMU's attitude turns is, from the rows of extrinsicRPY:
// "IMU roll+ is lidar pitch+; pitch+ is lidar roll−; yaw+ is lidar yaw+". Not square: ", 17° off".
std::string anglesInWords(const Eigen::Matrix3d& rpy);

}  // namespace lio_sam_offline
