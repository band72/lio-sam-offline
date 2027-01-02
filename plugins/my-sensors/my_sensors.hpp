#pragma once
// My sensors: settings saved as a sensor model of one's own, listed with the built-in models, and the settings last used,
// offered first when importing.
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "sensors.hpp"

namespace lio_sam_offline {

// LIO_SAM_SENSORS, or lio-sam-offline/sensors in $XDG_DATA_HOME or ~/.local/share; on Windows in %LOCALAPPDATA%.
std::string mySensorsFolder();
// LIO_SAM_LAST_SETTINGS, or lio-sam-offline/last-settings.yaml in $XDG_STATE_HOME or ~/.local/state; on Windows in
// %LOCALAPPDATA%.
std::string lastSettingsPath();

// The file name of a model: "OS1-64 + 3DM-GX5-25" is "os1-64-3dm-gx5-25". Throws std::runtime_error if nothing is left.
std::string sensorSlug(const std::string& label);
bool mySensorTaken(const std::string& label, const std::string& folder = mySensorsFolder());
// Writes every setting with `label` as the first line, replacing a model of the same file name. Returns its name,
// "mine/" and the file name, as --sensor takes it. Throws std::runtime_error if it cannot be written.
std::string saveMySensor(const Config& config, const std::string& label, const std::string& folder = mySensorsFolder());
// In order of label. None if the folder is not there; files that cannot be read are left out.
std::vector<Preset> mySensorPresets(const std::string& folder = mySensorsFolder());
// The built-in models, then mine.
std::vector<Preset> presetsWithMine();

// Never throws: not being able to remember them stops nothing.
void rememberSettings(const Config& config, const std::string& path = lastSettingsPath());
// None if there are none, or they cannot be read.
std::optional<Config> lastSettings(const std::string& path = lastSettingsPath());

}  // namespace lio_sam_offline
