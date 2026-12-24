#include <unistd.h>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/coordinates.hpp"
#include "lio_sam_offline/georeference.hpp"
#include "lio_sam_offline/las.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "lio_sam_offline/report.hpp"
#include "sensors.hpp"

using namespace lio_sam_offline;

namespace {

constexpr const char* kUsage =
    "usage: lio-sam-offline info BAG (--sensor MODEL | --config PARAMS.yaml)\n"
    "       lio-sam-offline process BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER\n"
    "       lio-sam-offline georeference MAP BAG --out FOLDER [--epsg CODE] [--antenna X,Y,Z] [--gps-topic TOPIC]\n"
    "       lio-sam-offline adjust MAP --out FOLDER [--control POINTS.csv]\n"
    "       lio-sam-offline report MAP --out REPORT.html [--bag BAG] [--antenna X,Y,Z] [--gps-topic TOPIC]\n"
    "                              [--project TEXT] [--client TEXT] [--surveyor TEXT] [--notes TEXT]\n"
    "       lio-sam-offline export MAP --out FILE.las|.ply|.pcd|.csv [--epsg CODE] [--only-z LOW,HIGH] [--without-z LOW,HIGH]\n"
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
  if (const auto text = describe(mapper.forcedClosure()); !text.empty()) std::printf("%s\n", text.c_str());
  return interrupted ? 130 : 0;
}

using Options = std::map<std::string, std::string>;

std::string get(const Options& options, const char* name) {
  const auto it = options.find(name);
  return it == options.end() ? "" : it->second;
}

int epsgOf(const Options& options) {
  const std::string text = get(options, "--epsg");
  if (text.empty() || text == "auto") return 0;
  if (text.size() > 6 || text.find_first_not_of("0123456789") != std::string::npos)
    throw std::runtime_error("--epsg: '" + text + "' is not a number such as 32619, or auto");
  return std::stoi(text);
}

Eigen::Vector3d antennaOf(const Options& options) {
  Eigen::Vector3d at = Eigen::Vector3d::Zero();
  const std::string text = get(options, "--antenna");
  char extra;
  if (!text.empty() && std::sscanf(text.c_str(), "%lf,%lf,%lf%c", &at.x(), &at.y(), &at.z(), &extra) != 3)
    throw std::runtime_error("--antenna: expected three numbers in metres, such as 0,0,0.35");
  return at;
}

std::vector<GnssFix> readFixes(const std::string& bag, const Options& options) {
  std::vector<GnssFix> fixes;
  BagHandlers h;
  h.gnssTopic = get(options, "--gps-topic");
  h.onGnss = [&](const GnssFix& f) { fixes.push_back(f); };
  readBag(bag, h);
  return fixes;
}

void print(const GpsFit& f) {
  std::printf(
      "GPS: %zu positions compared, %zu used\n     horizontal median %.2f m, 95%% within %.2f m, largest %.2f m\n     height median %.2f m\n",
      f.compared, f.used, f.horizontalMedian, f.horizontal95, f.horizontalMax, f.verticalMedian);
}

int placeWithGps(const std::string& map, const std::string& bag, const Options& options) {
  const std::string out = get(options, "--out");
  checkOutputFolder(out);
  const auto result = georeference(openMap(map), readFixes(bag, options), epsgOf(options), antennaOf(options));
  saveMap(result.map, out);
  std::printf("coordinate system: %s (EPSG:%d)\n", crsName(result.map.epsg).c_str(), result.map.epsg);
  print(result.fit);
  std::printf("map: %s\n", out.c_str());
  return 0;
}

int adjustMap(const std::string& path, const Options& options) {
  const std::string out = get(options, "--out"), control = get(options, "--control");
  checkOutputFolder(out);
  Map map = openMap(path);
  if (!control.empty()) addSurveyed(map.landmarks, readLandmarks(control));
  const Adjustment result = adjust(map);
  saveMap(result.map, out);
  for (const auto& e : result.errors) std::printf("%-16s %8.3f m -> %.3f m\n", e.name.c_str(), e.before, e.after);
  for (const auto& l : result.map.landmarks)
    if (const auto e = surveyError(result.map, l); e && l.check)
      std::printf("%-16s %8s      %.3f m  (check point)\n", l.name.c_str(), "", *e);
  if (const auto doubt = doubtfulPoint(map))
    std::printf("check %s: the other points put it %.2f m from its surveyed position, where about %.2f m is normal\n",
                doubt->name.c_str(), doubt->distance, doubt->expected);
  std::printf("largest move: %.3f m\nmap: %s\n", result.largestMove, out.c_str());
  return 0;
}

int report(const std::string& path, const Options& options) {
  const Map map = openMap(path);
  ReportDetails d;
  d.project = get(options, "--project"), d.client = get(options, "--client"), d.surveyor = get(options, "--surveyor"),
  d.notes = get(options, "--notes");
  const std::string bag = get(options, "--bag");
  // Names only: the report may go to a client.
  const auto nameOf = [](const std::string& p) { return std::filesystem::path(p + "/").parent_path().filename().string(); };
  d.map = nameOf(path);
  if (!bag.empty()) d.recording = nameOf(bag);
  if (!bag.empty()) d.gps = compareWithGps(map, readFixes(bag, options), antennaOf(options));
  try {
    d.doubt = doubtfulPoint(map);
  } catch (const std::exception&) {  // only a hint
  }
  d.written = std::time(nullptr);
  writeReport(map, d, get(options, "--out"));
  return 0;
}

std::optional<ElevationRange> elevationsOf(const Options& options, const char* name) {
  if (!options.count(name)) return std::nullopt;
  const std::string text = get(options, name);
  const auto comma = text.find(',');
  ElevationRange r;
  const auto read = [](const std::string& s, double& to) {  // empty: no limit
    char extra;
    return s.empty() || (std::sscanf(s.c_str(), "%lf%c", &to, &extra) == 1 && !std::isnan(to));
  };
  if (comma == std::string::npos || text.size() == 1 || !read(text.substr(0, comma), r.low) ||
      !read(text.substr(comma + 1), r.high))
    throw std::runtime_error(std::string(name) + ": expected two elevations in metres, such as 10,25.5 or 10, or ,25.5");
  return r;
}

int exportTo(const std::string& path, const Options& options) {
  const std::string out = get(options, "--out");
  const ElevationFilter filter{elevationsOf(options, "--only-z"), elevationsOf(options, "--without-z")};
  const bool csv = out.size() > 4 && out.compare(out.size() - 4, 4, ".csv") == 0;
  if (csv && (filter.only || filter.without))
    throw std::runtime_error("--only-z and --without-z are for the map's points; a .csv file holds the path");
  Map map = openMap(path);
  if (const int epsg = epsgOf(options)) {
    if (!map.origin)
      throw std::runtime_error(
          "this map is not in survey coordinates yet, so it has no coordinate system; use georeference or adjust first");
    if (map.epsg != 0 && map.epsg != epsg)
      throw std::runtime_error("this map is in EPSG:" + std::to_string(map.epsg) +
                               "; to change that, use georeference with the other code");
    map.epsg = epsg;
  }
  if (csv) return exportTrajectory(map, out), 0;
  const Map clipped = clip(map, filter);
  exportMap(clipped, out);
  if (filter.only || filter.without) std::printf("points: %zu of %zu\n", clipped.cloud->size(), map.cloud->size());
  return 0;
}

int run(const std::vector<std::string>& args) {
  std::map<std::string, std::string> options;
  if (args.size() == 1 && args[0] == "sensors") {
    for (const auto& p : sensorPresets()) std::printf("%-18s %s\n", p.name.c_str(), p.label.c_str());
    return 0;
  }
  if (args.size() < 2) return -1;
  const std::size_t first = args[0] == "georeference" ? 3 : 2;  // of the options
  if (args.size() < first || (args.size() - first) % 2 != 0) return -1;
  for (std::size_t i = first; i < args.size(); i += 2)
    if (!options.emplace(args[i], args[i + 1]).second) return -1;
  const auto has = [&](const char* name) { return options.count(name) == 1; };
  if (args[0] == "settings" && options.size() == 1 && has("--out")) return saveConfig(presetConfig(args[1]), options["--out"]), 0;
  const auto only = [&](const std::set<std::string>& known) {
    for (const auto& [name, value] : options)
      if (!known.count(name)) return false;
    return has("--out");
  };
  if (args[0] == "georeference")
    return only({"--out", "--epsg", "--antenna", "--gps-topic"}) ? placeWithGps(args[1], args[2], options) : -1;
  if (args[0] == "adjust") return only({"--out", "--control"}) ? adjustMap(args[1], options) : -1;
  if (args[0] == "report")
    return only({"--out", "--bag", "--antenna", "--gps-topic", "--project", "--client", "--surveyor", "--notes"})
               ? report(args[1], options)
               : -1;
  if (args[0] == "export") return only({"--out", "--epsg", "--only-z", "--without-z"}) ? exportTo(args[1], options) : -1;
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
