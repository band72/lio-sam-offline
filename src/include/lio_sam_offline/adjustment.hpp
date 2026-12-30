#pragma once
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

// How far Adjust trusts each measurement: one standard deviation, in metres and radians. Fixed: they are not taken from the
// survey, nor estimated from the map.
namespace trust {
constexpr double kStepMetres = 0.02, kStepRadians = 0.005;  // per square root of a metre travelled
constexpr double kStepLeast = 0.05;                         // metres that every step counts for at least
constexpr double kSightingMetres = 0.05;                    // about the spacing of map points
constexpr double kSurveyMetres = 0.01;
constexpr double kLevelRadians = 0.02;  // the first keyframe is levelled by gravity
}  // namespace trust

// How far a landmark is from where it should be, in metres: from its surveyed coordinates, or for
// one without them, between its sightings.
struct LandmarkError {
  std::string name;
  double before;  // after only turning and shifting the whole map into place
  double after;
};

// Where a point on the vehicle was at a keyframe, by a measurement from outside such as GNSS.
struct KnownPosition {
  std::size_t keyframe;
  double time;               // seconds; positions close in time share most of their error
  Eigen::Vector3d position;  // in the map's coordinates
  Eigen::Vector3d sigma;     // one standard deviation, metres
  // If it is of a moment between two keyframes: how far the point had moved from where it was at this one, along the axes of
  // the sensor at this one.
  Eigen::Vector3d moved = Eigen::Vector3d::Zero();
};

struct Adjustment {
  Map map;  // a new map; the input is not touched
  std::vector<LandmarkError> errors;
  double largestMove = 0;             // furthest any keyframe moved relative to the unadjusted path, in metres
  std::size_t known = 0;              // known positions
  std::vector<std::size_t> rejected;  // the keyframes of those that disagree too much to have had a say
};

// Bends the path so that landmarks meet their surveyed coordinates and repeated sightings of one
// landmark meet each other, then rebuilds the map. With surveyed landmarks, the result is in survey
// coordinates (see Map::origin). The result depends only on `map`.
// Throws std::runtime_error, saying what is missing, if the landmarks cannot correct the map.
Adjustment adjust(const Map& map);
// The same, and also bends the path towards `known` positions of the point `lever` (in the lidar's axes): as far as their
// accuracy asks for, while the scans keep the shape in between. Those that contradict the rest are left out. The map
// must have its survey coordinates already. The result is a new start for later adjustments: they keep what this one did.
Adjustment adjust(const Map& map, const std::vector<KnownPosition>& known, const Eigen::Vector3d& lever);

// Whether everything that the last Adjust combined agrees as well as `trust` says it should.
struct GlobalTest {
  double sumOfSquares;  // of all that was left, each in its standard deviations
  int redundancy;       // measurements beyond those that were needed
  double low, high;     // between which the sum lies in 95 of 100 cases if `trust` is right
  double factor() const { return sumOfSquares / redundancy; }
};
// Repeats the adjustment for this. Nothing if the map or its landmarks have changed since, if nothing is redundant, or if
// known positions took part.
std::optional<GlobalTest> globalTest(const Map& map);

// How to shift and turn the map into survey coordinates, as adjust() does before it bends the path. For a map that is there
// already, only its origin. Nothing if the landmarks do not say.
std::optional<Eigen::Isometry3d> surveyPlacement(const Map& map);

// The map after moving it as a whole. All offsets are map minus survey, in metres.
struct WholeMove {
  struct Point {
    std::string name;
    std::optional<Eigen::Vector3d> before;  // nothing if the map was not in survey coordinates yet
    Eigen::Vector3d after;                  // z is 0 if the height was not surveyed
    bool horizontal, height;                // which parts it was moved onto; neither for a check point
  };
  Map map;
  std::vector<Point> points;                        // every surveyed landmark that is placed in the map
  double turn = 0;                                  // radians, counterclockwise seen from above
  bool turned = false;                              // false: a single point, or points at one place, only shift it
  Eigen::Vector3d shift = Eigen::Vector3d::Zero();  // of the middle of the control points. 0 if it had no survey coordinates
  // How far the end of the path that is farthest from the points moves if one of them is off by 5 cm: large for points close
  // together.
  double farEnd = 0;
};
constexpr double kFarEndNoticeable = 0.25;  // metres of `farEnd` that are worth a warning

// The last step, after editing and correcting: shifts the whole map and turns it about the vertical onto its control points, by
// least squares, using the parts that each corrects. The shape stays as it is, so what does not fit is left at the points.
// Takes two control points, or one if the map is in survey coordinates already; then heights alone do, too.
// Throws std::runtime_error, saying what is missing.
WholeMove moveToControl(const Map& map);

// A surveyed landmark that the others contradict.
struct Doubt {
  std::string name;
  double distance;  // metres between its surveyed position and where the other landmarks put it
  double expected;  // how far apart these would normally be, given the distance to other landmarks
};

// After adjusting, every landmark fits, even a mistyped one. This leaves out each in turn instead and names
// the one without which the others fit best, if where they put it is a surprise. Needs four surveyed landmarks. One bad landmark
// spoils its neighbours' figures too, so correct it and ask again.
std::optional<Doubt> doubtfulPoint(const Map& map);

// What would make the control more trustworthy, most important first.
struct Advice {
  std::string text;
  std::optional<std::size_t> keyframe;  // where to look, if it is about a place
};
std::vector<Advice> coverageAdvice(const Map& map);

// For the audit trail, in metres.
std::string describe(const Adjustment& result);
std::string describe(const WholeMove& result);

}  // namespace lio_sam_offline
