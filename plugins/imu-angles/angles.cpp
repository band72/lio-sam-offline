#include "angles.hpp"

#include <cmath>

#include "mounting.hpp"

namespace lio_sam_offline {

std::string measuredInWords(const Eigen::Matrix3d& rot) {
  return "IMU x points " + directionOf(rot.col(0)) + "; y " + directionOf(rot.col(1)) + "; z " + directionOf(rot.col(2));
}

std::string anglesInWords(const Eigen::Matrix3d& rpy) {
  static const char* const kTurns[] = {"roll", "pitch", "yaw"};
  std::string out;
  for (int i = 0; i < 3; ++i) {
    const Eigen::Vector3d axis = rpy.row(i).transpose();
    int nearest = 0;
    axis.cwiseAbs().maxCoeff(&nearest);
    const bool plus = axis(nearest) >= 0;
    const double n = axis.norm(), off = n > 0 ? std::acos(std::min(1.0, std::abs(axis(nearest)) / n)) * 180 / M_PI : 90;
    if (i > 0) out += "; ";
    out += std::string(i == 0 ? "IMU " : "") + kTurns[i] + "+ is lidar " + kTurns[nearest] + (plus ? "+" : "−");
    if (off >= 1) out += ", " + std::to_string(int(std::lround(off))) + "° off";
  }
  return out;
}

}  // namespace lio_sam_offline
