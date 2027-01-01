#include "my_sensors.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace lio_sam_offline {

namespace fs = std::filesystem;

namespace {

fs::path home() {
  const char* h = std::getenv("HOME");
  return h && *h ? h : ".";
}

std::string textOf(const fs::path& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

// Written whole or not at all.
void writeWhole(const fs::path& path, const std::string& text) {
  fs::create_directories(path.parent_path());
  const fs::path part = path.string() + ".part";
  {
    std::ofstream out(part);
    out << text;
    if (!out) throw std::runtime_error("cannot write " + path.string());
  }
  fs::rename(part, path);
}

// The settings as their file holds them.
std::string yamlOf(const Config& config, const fs::path& near) {
  const fs::path part = near.string() + ".settings";
  fs::create_directories(near.parent_path());
  saveConfig(config, part.string());
  std::string text = textOf(part);
  fs::remove(part);
  return text;
}

}  // namespace

std::string mySensorsFolder() {
  if (const char* given = std::getenv("LIO_SAM_SENSORS"); given && *given) return given;
  if (const char* data = std::getenv("XDG_DATA_HOME"); data && *data)
    return (fs::path(data) / "lio-sam-offline" / "sensors").string();
  return (home() / ".local" / "share" / "lio-sam-offline" / "sensors").string();
}

std::string lastSettingsPath() {
  if (const char* given = std::getenv("LIO_SAM_LAST_SETTINGS"); given && *given) return given;
  if (const char* state = std::getenv("XDG_STATE_HOME"); state && *state)
    return (fs::path(state) / "lio-sam-offline" / "last-settings.yaml").string();
  return (home() / ".local" / "state" / "lio-sam-offline" / "last-settings.yaml").string();
}

std::string sensorSlug(const std::string& label) {
  std::string out;
  for (const unsigned char c : label) {
    if (std::isalnum(c))
      out += char(std::tolower(c));
    else if (!out.empty() && out.back() != '-')
      out += '-';
  }
  while (!out.empty() && out.back() == '-') out.pop_back();
  if (out.empty()) throw std::runtime_error("The name needs at least one letter or digit.");
  return out;
}

bool mySensorTaken(const std::string& label, const std::string& folder) {
  std::error_code ignored;
  return fs::exists(fs::path(folder) / (sensorSlug(label) + ".yaml"), ignored);
}

std::string saveMySensor(const Config& config, const std::string& label, const std::string& folder) {
  std::string line = label;
  std::replace(line.begin(), line.end(), '\n', ' ');
  const std::string slug = sensorSlug(line);
  const fs::path path = fs::path(folder) / (slug + ".yaml");
  try {
    writeWhole(path, "# " + line + "\n# Saved in LIO-SAM Offline as a sensor model of one's own.\n" + yamlOf(config, path));
  } catch (const fs::filesystem_error& e) {
    throw std::runtime_error("cannot save the sensor model in " + folder + ": " + e.what());
  }
  return "mine/" + slug;
}

std::vector<Preset> mySensorPresets(const std::string& folder) {
  std::vector<Preset> out;
  std::error_code ignored;
  if (!fs::is_directory(folder, ignored)) return out;
  for (const auto& entry : fs::directory_iterator(folder, ignored)) {
    if (entry.path().extension() != ".yaml") continue;
    Preset p;
    p.name = "mine/" + entry.path().stem().string();
    p.yaml = textOf(entry.path());
    std::string first = p.yaml.substr(0, p.yaml.find('\n'));
    p.label = first.rfind("# ", 0) == 0 ? first.substr(2) : entry.path().stem().string();
    try {
      parseConfig(p.yaml, p.name);
    } catch (const std::exception&) {
      continue;
    }
    out.push_back(std::move(p));
  }
  std::sort(out.begin(), out.end(), [](const Preset& a, const Preset& b) { return a.label < b.label; });
  return out;
}

std::vector<Preset> presetsWithMine() {
  std::vector<Preset> all = sensorPresets();
  for (auto& p : mySensorPresets()) all.push_back(std::move(p));
  return all;
}

void rememberSettings(const Config& config, const std::string& path) {
  try {
    writeWhole(path, "# The settings last used in LIO-SAM Offline.\n" + yamlOf(config, path));
  } catch (...) {
  }
}

std::optional<Config> lastSettings(const std::string& path) {
  try {
    std::error_code ignored;
    if (!fs::exists(path, ignored)) return std::nullopt;
    return loadConfig(path);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

}  // namespace lio_sam_offline
