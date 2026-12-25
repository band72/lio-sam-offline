#pragma once
// How finely to map: values that go together, for Settings to fill in.
#include <string>
#include <utility>
#include <vector>

#include "lio_sam_offline/config.hpp"

namespace lio_sam_offline {

struct TuningPreset {
  std::string label;
  std::string about;
  std::vector<std::pair<std::string, double>> values;  // by name in the settings file
};

// `imported`: the settings of the sensor. A preset may shorten its range, but never lengthens it.
std::vector<TuningPreset> tuningPresets(const Config& imported);

}  // namespace lio_sam_offline
