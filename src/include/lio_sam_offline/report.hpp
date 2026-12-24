#pragma once
#include <ctime>
#include <optional>
#include <string>

#include "lio_sam_offline/adjustment.hpp"
#include "georeference.hpp"

namespace lio_sam_offline {

// What the map itself does not know. Everything is optional.
struct ReportDetails {
  std::string project, client, surveyor, notes;
  std::string map, recording, sensor;
  std::optional<GpsFit> gps;
  std::optional<Doubt> doubt;
  std::time_t written = 0;
};

// Root mean square errors, in the unit of the map's numbers.
struct Accuracy {
  std::size_t points = 0, heights = 0;
  double x = 0, y = 0, horizontal = 0, height = 0;
};
// Over the placed landmarks with surveyed coordinates that are check points, or those that are not.
Accuracy accuracy(const Map& map, bool checkPoints);

// A web page that needs no other files, in the map's units: summary, the landmarks used to place and correct the map
// with their errors before and after, plan, path, control and check points, and
// what weakens the result. Made to be printed.
std::string surveyReport(const Map& map, const ReportDetails& details);
void writeReport(const Map& map, const ReportDetails& details, const std::string& path);

}  // namespace lio_sam_offline
