#pragma once
#include <ctime>
#include <optional>
#include <string>

#include "lio_sam_offline/adjustment.hpp"
#include "georeference.hpp"
#include "track_check.hpp"

namespace lio_sam_offline {

// What the map itself does not know. Everything is optional.
struct ReportDetails {
  std::string project, client, surveyor, notes;
  std::string map, recording, sensor;
  std::optional<GpsFit> gps;
  std::optional<Doubt> doubt;
  std::optional<Comparison> comparison;  // of the path with `reference`
  std::string reference;
  std::string referenceSystem;  // that its coordinates were converted from, see convertedFrom()
  // How accurate the check points were surveyed themselves (RMSE in meters, both horizontal axes together). 0: not known.
  double surveyHorizontal = 0, surveyHeight = 0;
  std::time_t written = 0;
};

// Root mean square errors, in the unit of the map's numbers.
struct Accuracy {
  std::size_t points = 0, horizontals = 0, heights = 0;  // the last two: those of which that part counts
  double x = 0, y = 0, horizontal = 0, height = 0;
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();  // of the errors with their signs
};
// Over the placed landmarks with surveyed coordinates that are check points, or those that are not.
Accuracy accuracy(const Map& map, bool checkPoints);

// NSSDA horizontal accuracy at 95% confidence, in the unit of `a`. `uneven`: the errors in x and y differ too much for
// its usual factor.
struct Horizontal95 {
  double value;
  bool uneven;
};
Horizontal95 horizontal95(const Accuracy& a);
// The ASPRS Edition 2 accuracy class in whole cm for an RMSE in meters.
int asprsClass(double meters);
// Whether one of `n` errors is so far beyond the others that ASPRS asks to find out why before stating an accuracy.
bool farBeyond(double errorMeters, double rmseMeters, std::size_t n);
// Whether a mean is clearly not chance, and more than the quarter of the RMSE that ASPRS recommends as the most.
bool leans(double meanMeters, double rmseMeters, std::size_t n);

// The statements that ASPRS Edition 2 words, as HTML, for the accuracy `check` in meters; `survey`: that of the check points.
std::string asprsStatements(const Accuracy& check, double surveyHorizontal, double surveyHeight,
                            const LengthUnit& unit = LengthUnit{1, "m", "meters"});

// A web page that needs no other files, in the map's units: summary, the landmarks used to place and correct the map
// with their errors before and after, plan, path, control and check points, the errors along the path, and
// what weakens the result. Made to be printed.
std::string surveyReport(const Map& map, const ReportDetails& details);
void writeReport(const Map& map, const ReportDetails& details, const std::string& path);

}  // namespace lio_sam_offline
