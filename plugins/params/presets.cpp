#include "presets.hpp"

#include <algorithm>

namespace lio_sam_offline {

// The values in which the three files in https://github.com/band72/lio-sam-ros2/tree/ros2/config differ:
// params_survey_grade.yaml, params_med_accuracy_slow.yaml and params_med_accuracy_fast.yaml.
std::vector<TuningPreset> tuningPresets(const Config& imported) {
  const auto preset = [&](const char* label, const char* about, double range, double surface, double edge, double interval,
                          double distance, double angle, double match, double loop, double loopFrames) {
    return TuningPreset{label,
                        about,
                        {{"lidarMaxRange", std::min(range, double(imported.lidarMaxRange))},
                         {"odometrySurfLeafSize", surface},
                         {"mappingCornerLeafSize", edge},
                         {"mappingSurfLeafSize", surface},
                         {"mappingProcessInterval", interval},
                         {"surroundingkeyframeAddingDistThreshold", distance},
                         {"surroundingkeyframeAddingAngleThreshold", angle},
                         {"surroundingKeyframeSearchRadius", match},
                         {"historyKeyframeSearchRadius", loop},
                         {"historyKeyframeSearchNum", loopFrames}}};
  };
  return {
      preset("Survey grade", "The densest map. Takes more than twice as long, and about ten times the space.", 1000, 0.2, 0.1, 0,
             0.1, 0.05, 50, 15, 25),
      preset("Medium accuracy, slow", "A dense map. Takes about a quarter longer, and about four times the space.", 50, 0.3, 0.15,
             0, 0.2, 0.05, 50, 15, 25),
      preset("Medium accuracy, fast", "A somewhat denser map in about the same time, with twice the space.", 50, 0.3, 0.15, 0.1,
             0.5, 0.1, 30, 10, 15),
  };
}

}  // namespace lio_sam_offline
