#include <gtest/gtest.h>

#include "guide.hpp"

using namespace lio_sam_offline;

namespace {

Map made() {
  Map map;
  map.cloud.reset(new MapCloud);
  map.cloud->push_back({});
  map.trajectory = {{0, Eigen::Vector3d::Zero()}};
  return map;
}
std::string nextOf(const std::vector<GuideStep>& steps) {
  const auto* next = nextStep(steps);
  return next ? next->action : "";
}

}  // namespace

TEST(Guide, StartsWithTheRecording) {
  const auto steps = surveySteps(Map(), AuditTrail());
  ASSERT_EQ(steps.size(), 7u);
  EXPECT_EQ(nextOf(steps), "import");
}

TEST(Guide, GoesOnThroughWhatHasBeenDone) {
  Map map = made();
  AuditTrail trail;
  record(trail, {"run", "Mapped", "", "", {}, {}});
  EXPECT_EQ(nextOf(surveySteps(map, trail)), "cleanMap");
  record(trail, {"clean", "Removed", "", "", {}, {}});
  EXPECT_EQ(nextOf(surveySteps(map, trail)), "georeference");
  map.origin = Eigen::Vector3d(1, 2, 3);
  EXPECT_EQ(nextOf(surveySteps(map, trail)), "menu_adjust");
  record(trail, {"adjust", "Adjusted", "", "", {}, {}});
  EXPECT_EQ(nextOf(surveySteps(map, trail)), "report");
  record(trail, {"export", "Survey report", "", "", {}, {}});
  EXPECT_EQ(nextOf(surveySteps(map, trail)), "certifyingMap");
}

TEST(Guide, AnUndoneStepIsToBeDoneAgain) {
  AuditTrail trail;
  record(trail, {"run", "Mapped", "", "", {}, {}});
  record(trail, {"clean", "Removed", "", "", {}, {}});
  record(trail, {"undo", "", "", "", {}, {2}});
  EXPECT_EQ(nextOf(surveySteps(made(), trail)), "cleanMap");
}

TEST(Guide, FlagsSlamWarningsAndSaysWhenThereIsNoLog) {
  Map map = made();
  EXPECT_EQ(surveySteps(map, {})[1].state, GuideStep::Unknown);
  map.slam = SlamLog();
  EXPECT_EQ(surveySteps(map, {})[1].state, GuideStep::Done);
  map.slam->events = {{SlamEvent::FewFeatures, 0, 0, 0, 1, ""}};
  EXPECT_EQ(surveySteps(map, {})[1].state, GuideStep::Look);
}
