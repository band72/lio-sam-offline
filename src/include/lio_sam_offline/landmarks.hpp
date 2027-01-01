#pragma once
#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace lio_sam_offline {

struct Map;

// Where one keyframe saw a landmark, relative to the sensor. Stays true when the path is adjusted.
struct Sighting {
  std::size_t keyframe;
  Eigen::Vector3d local;
  bool beforeRebuild = false;  // marked before rebuildMap() last made the points again, so not on those
};

struct Landmark {
  std::string name;
  std::vector<Sighting> seen;               // empty: not located in the map yet
  std::optional<Eigen::Vector3d> surveyed;  // full survey coordinates
  bool hasHeight = true;                    // false: only x and y were surveyed, and z means nothing
  bool check = false;                       // true: Adjust ignores it, so that its error shows how accurate the map is
  bool used = false;                        // the last Adjust used it as it is now
  // Which parts of the surveyed position count, for Adjust and in the totals. At least one does: see setCorrections().
  bool horizontal = true, vertical = true;
};

// What Adjust corrects at this landmark, once it is placed. Both false for a check point.
bool correctsHorizontal(const Landmark& landmark);
bool correctsHeight(const Landmark& landmark);
// Neither makes it a check point. `height` means nothing if the height was not surveyed.
void setCorrections(Landmark& landmark, bool horizontal, bool height);
const char* useOf(const Landmark& landmark);  // "control", "horizontal", "vertical" or "check"

// The sighting behind point number `point` of the map cloud.
// Throws std::runtime_error if the map does not record which keyframe each point came from.
Sighting sightingOf(const Map& map, std::size_t point);
Eigen::Vector3d positionOf(const Map& map, const Sighting& sighting);  // in the map cloud's coordinates

// A landmark's average map position minus its surveyed position; z is 0 if the height was not surveyed.
// Nothing if either is missing, or if the map is not in survey coordinates yet.
std::optional<Eigen::Vector3d> surveyOffset(const Map& map, const Landmark& landmark);
// Its length, of only those parts that count.
std::optional<double> surveyError(const Map& map, const Landmark& landmark);

// How a landmark helped to make the path what it is. Only one that did not is a fair test of the map.
enum class Influence {
  None,
  Placed,      // the map was shifted and turned onto it
  LastAdjust,  // adjusting again without it undoes this
  Edited,      // the path was edited by hand where it was placed, perhaps to make it fit
  ForGood      // the path has been edited or corrected since, so Adjust starts from what it had bent
};
Influence influenceOf(const Map& map, const Landmark& landmark);
// Whether moveToControl() was the last step and used this control point, with the coordinates and parts that it has now.
bool heldByWholeMove(const Map& map, const Landmark& landmark);

// Throws std::runtime_error if the name is empty or would break a CSV file.
void checkLandmarkName(const std::string& name);

// Reads surveyed points (name,x,y,z with or without a header line; z may be left out, and one of the words of useOf() may
// follow it) or a file from writeLandmarks().
// Throws std::runtime_error naming the line that cannot be read.
// `meters`: in one unit of the file's coordinates.
std::vector<Landmark> readLandmarks(const std::string& path, double meters = 1);

// One line per sighting. Positions are full coordinates. Replaces `path` only once complete.
void writeLandmarks(const Map& map, const std::string& path, double meters = 1);

// Takes surveyed coordinates from `from`: matches landmarks by name and appends new ones.
void addSurveyed(std::vector<Landmark>& landmarks, const std::vector<Landmark>& from);

// The landmarks of `from` placed on another map of the same recording, such as one made with other settings.
// They are found by time. Sightings the new path does not reach are dropped, and none are left if the two were not
// recorded at the same time.
std::vector<Landmark> carryLandmarks(const Map& from, const Map& to);

}  // namespace lio_sam_offline
