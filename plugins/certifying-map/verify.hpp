#pragma once
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/report.hpp"

namespace lio_sam_offline {

// What a Board asks for, in meters. 0: not said. `target`: the ASPRS accuracy class (RMSE); `survey`: how accurate the
// check points were surveyed themselves.
struct Criteria {
  double targetH = 0, targetV = 0, surveyH = 0, surveyV = 0;
  // Corners of the only part of the site to judge, full coordinates; empty: the whole site. See plugins/approved-area.
  std::vector<Eigen::Vector2d> area = {};
};

struct Deficiency {
  std::string what, where, advice;
};

// Measured: there was no target to meet.
enum class Verdict { NotVerified, Measured, Meets, Misses };

struct PointResult {
  std::string name;
  bool check = false;
  bool automatic = false;                 // not marked in the map: found as a corner or pole beside the surveyed place
  std::optional<Eigen::Vector3d> offset;  // map minus survey, meters
  bool hasHeight = true;
  bool hasFlat = true;   // x and y were measured
  bool counted = false;  // in the accuracy
  std::string note;
  Eigen::Vector2d at = Eigen::Vector2d::Zero();  // where it was surveyed
  bool outside = false;                          // of the approved area
};

struct Verification {
  Accuracy check, control;            // meters
  std::optional<int> classH, classV;  // ASPRS classes in cm, from the check points
  double nssdaH = 0, nssdaV = 0;      // meters, at 95% confidence
  Verdict verdict = Verdict::NotVerified;
  bool heightOnly = false;  // a point cloud with too few corners and poles: the verdict says nothing of x and y
  std::vector<PointResult> points;
  std::size_t unmeasured = 0;  // check points that could not be measured: then the accuracy is not verified
  std::vector<Deficiency> deficiencies;
};

// `submitted`: the control and check points handed in, in meters; empty if none were. Their coordinates are the ones the
// map is measured against.
Verification verify(const Map& map, const std::vector<Landmark>& submitted, const Criteria& criteria);

}  // namespace lio_sam_offline
