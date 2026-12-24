#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <map>
#include <string>
#include <vector>

#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "sensors.hpp"

using namespace lio_sam_offline;

namespace {

constexpr const char* kUsage =
    "usage: lio-sam-offline info BAG (--sensor MODEL | --config PARAMS.yaml)\n"
    "       lio-sam-offline process BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER\n"
    "       lio-sam-offline sensors                            list the models\n"
    "       lio-sam-offline settings MODEL --out PARAMS.yaml   write a model's settings to a file, to change them\n";

volatile std::sig_atomic_t interrupted = 0;

Config load(const std::string& path) {
  Config config = loadConfig(path);
  for (const auto& key : config.unknownKeys)
    std::fprintf(stderr, "warning: %s: unknown setting '%s'\n", path.c_str(), key.c_str());
  return config;
}

int info(const std::string& bag, const Config& config) {
  const BagSummary s = summarizeBag(bag, config);
  std::printf(
      "lidar scans: %zu (%zu points, rings 0-%d, up to %.3f s per scan)\nIMU samples: %zu\nGNSS fixes: %zu\nlidar span: %.1f s\n",
      s.scans, s.points, s.maxRing, s.maxPointTime, s.imuSamples, s.fixes.size(), s.lidarSpan);
  return 0;
}

int process(const std::string& bag, const Config& config, const std::string& out) {
  checkOutputFolder(out);  // before the long part
  std::signal(SIGINT, [](int) {
    interrupted = 1;
    std::signal(SIGINT, SIG_DFL);  // a second Ctrl-C stops at once
  });
  using Clock = std::chrono::steady_clock;
  const auto begin = Clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(Clock::now() - begin).count(); };
  const bool terminal = isatty(STDERR_FILENO);
  double nextReport = 0;

  Mapper mapper(config);
  mapBag(bag, config, mapper, [&](const RunProgress& p) {
    if (elapsed() >= nextReport) {
      nextReport = elapsed() + (terminal ? 0.5 : 10);
      std::fprintf(stderr, "%s%zu/%zu scans, %zu keyframes, %.0f s%s", terminal ? "\r" : "", p.scansRead, p.scansTotal,
                   p.mapper.keyframes().size(), elapsed(), terminal ? " " : "\n");
    }
    return !interrupted;
  });
  if (terminal) std::fprintf(stderr, "\n");
  if (interrupted) std::fprintf(stderr, "interrupted: saving the map so far\n");

  saveMapFolder(out, mapper);
  std::printf("scans mapped: %zu\nscans skipped: %zu\nkeyframes: %zu\nloops closed: %zu\ntime: %.1f s\nmap: %s\n",
              mapper.mapped(), mapper.skipped(), mapper.keyframes().size(), mapper.loops().size(), elapsed(), out.c_str());
  return interrupted ? 130 : 0;
}

int run(const std::vector<std::string>& args) {
  std::map<std::string, std::string> options;
  if (args.size() == 1 && args[0] == "sensors") {
    for (const auto& p : sensorPresets()) std::printf("%-18s %s\n", p.name.c_str(), p.label.c_str());
    return 0;
  }
  if (args.size() < 2 || args.size() % 2 != 0) return -1;
  for (std::size_t i = 2; i < args.size(); i += 2)
    if (!options.emplace(args[i], args[i + 1]).second) return -1;
  const auto has = [&](const char* name) { return options.count(name) == 1; };
  if (args[0] == "settings" && options.size() == 1 && has("--out")) return saveConfig(presetConfig(args[1]), options["--out"]), 0;
  if (has("--config") == has("--sensor")) return -1;
  const auto settings = [&] {
    if (has("--config")) return load(options["--config"]);
    Config config = presetConfig(options["--sensor"]);
    findTopics(args[1], config);
    return config;
  };
  if (args[0] == "info" && options.size() == 1) return info(args[1], settings());
  if (args[0] == "process" && options.size() == 2 && has("--out")) return process(args[1], settings(), options["--out"]);
  return -1;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const int status = run({argv + 1, argv + argc});
    if (status >= 0) return status;
    std::fputs(kUsage, stderr);
    return 2;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
