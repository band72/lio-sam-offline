#pragma once
// From a recording to a report: which steps a map has behind it, and which comes next.
#include <string>
#include <vector>

#include "lio_sam_offline/audit.hpp"
#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

struct GuideStep {
  enum State { ToDo, Done, Look, Unknown };  // Look: done, but something in it wants reading
  std::string title;
  State state = ToDo;
  std::string detail;
  std::string action;  // the object name of the viewer's action that does it
};

std::vector<GuideStep> surveySteps(const Map& map, const AuditTrail& trail);
const GuideStep* nextStep(const std::vector<GuideStep>& steps);  // the first that is ToDo, or nullptr

}  // namespace lio_sam_offline
