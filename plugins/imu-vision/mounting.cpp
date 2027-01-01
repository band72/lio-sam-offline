#include "mounting.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace lio_sam_offline {
namespace {
constexpr double kDegree = M_PI / 180;
constexpr const char* kNames[3][2] = {{"forward", "back"}, {"left", "right"}, {"up", "down"}};
}  // namespace

std::string rotationProblem(const Eigen::Matrix3d& m) {
  // Wide enough for matrices written with three decimals.
  if (!m.allFinite() || !(m * m.transpose()).isIdentity(0.01))
    return "This is not a rotation: each row must have length 1, and the rows must be at right angles.";
  if (m.determinant() < 0) return "This mirrors the IMU, which no mounting can do: one row or column has the wrong sign.";
  return "";
}

std::string directionOf(const Eigen::Vector3d& v) {
  if (!(v.norm() > 0) || !v.allFinite()) return "nowhere";
  int axis = 0;
  const double most = v.cwiseAbs().maxCoeff(&axis);
  const std::string name = kNames[axis][v[axis] < 0];
  const double off = std::acos(std::min(1.0, most / v.norm())) / kDegree;
  if (off < 0.5) return name;
  char text[40];
  std::snprintf(text, sizeof text, ", %.0f° off", off);
  return name + text;
}

std::string axesInWords(const Eigen::Matrix3d& axes) {
  return "x " + directionOf(axes.col(0)) + "; y " + directionOf(axes.col(1)) + "; z " + directionOf(axes.col(2));
}

std::string positionInWords(const Eigen::Vector3d& p, double meters, const char* label) {
  std::string out;
  for (int i = 0; i < 3; ++i) {
    if (!(std::abs(p[i]) >= 0.0005)) continue;
    char text[60];
    std::snprintf(text, sizeof text, "%s%.3f %s %s", out.empty() ? "" : ", ", std::abs(p[i]) / meters, label,
                  kNames[i][p[i] < 0]);
    out += text;
  }
  return out.empty() ? "at the lidar" : out + " of the lidar";
}

double attitudeDisagreement(const Mounting& m) { return Eigen::AngleAxisd(Eigen::Matrix3d(m.rpy * m.rot)).angle() / kDegree; }

Mounting turned(const Mounting& m, int axis) {
  Eigen::Matrix3d quarter = Eigen::Matrix3d::Zero();  // written out, so that the numbers stay exact
  const int a = (axis + 1) % 3, b = (axis + 2) % 3;
  quarter(axis, axis) = 1, quarter(b, a) = 1, quarter(a, b) = -1;
  Mounting out = m;
  out.rot = (m.rot * quarter).array() + 0.0;  // not -0
  // The IMU's own offset between its attitude and its acceleration axes, extrinsicRPY × extrinsicRot, stays the same.
  out.rpy = (m.rpy * m.rot * out.rot.transpose()).array() + 0.0;
  return out;
}

}  // namespace lio_sam_offline
