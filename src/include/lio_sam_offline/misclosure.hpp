#pragma once
#include <Eigen/Core>
#include <string>

#include "coordinates.hpp"

namespace lio_sam_offline {

// How far a recording that ends where it started misses its start, found by matching the last scans to the first.
struct Misclosure {
  enum How { NotMeasured, TooShort, NoMatch, WeakMatch, ClearMatch } how = NotMeasured;
  // The end of the path as mapped minus where it should be, in metres along the axes of the run, before any correction.
  // NoMatch: minus the start itself, which is right only if the recording ends exactly there.
  Eigen::Vector3d error = Eigen::Vector3d::Zero();
  Eigen::Vector3d corrected = Eigen::Vector3d::Zero();  // the part that misclosureDistribute or loopClosureForce took out
  double length = 0;                                    // of the path, in metres

  bool measured() const { return how == WeakMatch || how == ClearMatch; }
  // Less than this may as well be the error of the match itself.
  bool worthSpreading() const { return measured() && corrected.isZero() && error.norm() >= 0.05; }
  Eigen::Vector3d left() const { return error - corrected; }
};

std::string ratioOf(double error, double length);  // such as "1:1700"
// One or two sentences; empty if there is nothing to say.
std::string describe(const Misclosure& misclosure, const LengthUnit& unit);
// For a path that is closed, but still ends `apart` metres from its start, as the recording did not end there: says so.
// Otherwise empty.
std::string describeGap(const Misclosure& misclosure, double apart, const LengthUnit& unit);

}  // namespace lio_sam_offline
