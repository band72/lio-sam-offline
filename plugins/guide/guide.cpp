#include "guide.hpp"

#include <algorithm>
#include <set>

#include "lio_sam_offline/slam_log.hpp"

namespace lio_sam_offline {

std::vector<GuideStep> surveySteps(const Map& map, const AuditTrail& trail) {
  const auto entries = trail.steps();
  std::set<std::size_t> undone;
  for (const auto& e : entries)
    if (e.step == "undo") undone.insert(e.about.begin(), e.about.end());
  const auto did = [&](const std::string& step, const std::string& details = "") {
    return std::any_of(entries.begin(), entries.end(), [&](const AuditStep& e) {
      return e.step == step && !undone.count(e.number) && e.details.rfind(details, 0) == 0;
    });
  };
  const auto done = [](bool yes) { return yes ? GuideStep::Done : GuideStep::ToDo; };
  const bool made = map.cloud && !map.trajectory.empty();

  std::vector<GuideStep> steps;
  steps.push_back({"Make the map from the recording", done(made), "Import a bag and press Run", "import"});

  GuideStep slam{"Read the SLAM warnings", GuideStep::ToDo, "", "slamWarnings"};
  if (made) {
    slam.state = !map.slam ? GuideStep::Unknown : map.slam->events.empty() ? GuideStep::Done : GuideStep::Look;
    slam.detail = map.slam ? describe(*map.slam) : "This map has no SLAM log. Process the recording again to get one";
  }
  steps.push_back(slam);

  steps.push_back({"Remove the vehicle and moving things", done(did("clean")),
                   "Set the box around the vehicle under Settings first", "cleanMap"});
  steps.push_back({"Put it in survey coordinates", done(map.origin.has_value()), "Needed for control points", "georeference"});

  const auto surveyed =
      std::count_if(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return l.surveyed.has_value(); });
  steps.push_back({"Tie it to control and adjust",
                   done(did("adjust") || did("move-whole") || did("localize") || !map.unadjusted.empty()),
                   std::to_string(surveyed) + " surveyed points marked", "menu_adjust"});
  steps.push_back({"Write the survey report", done(did("export", "Survey report")), "", "report"});
  steps.push_back({"Check the accuracy and certify", GuideStep::ToDo, "On a folder of submittals", "certifyingMap"});
  return steps;
}

const GuideStep* nextStep(const std::vector<GuideStep>& steps) {
  const auto it = std::find_if(steps.begin(), steps.end(), [](const GuideStep& s) { return s.state == GuideStep::ToDo; });
  return it == steps.end() ? nullptr : &*it;
}

}  // namespace lio_sam_offline
