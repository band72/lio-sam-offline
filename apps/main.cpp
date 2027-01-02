#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <future>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "map_unit.hpp"
#include "clean.hpp"
#include "lio_sam_offline/audit.hpp"
#include "localize_las.hpp"
#include "merge.hpp"
#include "guide.hpp"
#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "coordinates.hpp"
#include "georeference.hpp"
#include "lio_sam_offline/las.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "lio_sam_offline/rebuild.hpp"
#include "lio_sam_offline/report.hpp"
#include "lio_sam_offline/seal.hpp"
#include "../src/platform.hpp"
#include "control_lines.hpp"
#include "error_log.hpp"
#include "my_sensors.hpp"
#include "ros_topics.hpp"
#include "report_config.hpp"
#include "localize.hpp"
#include "../src/text_file.hpp"
#include "board_report.hpp"
#include "point_errors.hpp"
#include "submittal.hpp"
#include "sensors.hpp"
#include "track_check.hpp"
#include "track_file.hpp"

using namespace lio_sam_offline;

namespace {

constexpr const char* kUsage =
    "usage: lio-sam-offline info BAG (--sensor MODEL | --config PARAMS.yaml)\n"
    "       lio-sam-offline process BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER [--units UNITS]\n"
    "       lio-sam-offline rebuild MAP BAG (--sensor MODEL | --config PARAMS.yaml) --out FOLDER [--spacing LENGTH]\n"
    "                              [--scans all|keyframes]   all points of BAG on the path of MAP; spacing 0 keeps every one\n"
    "       lio-sam-offline georeference MAP BAG --out FOLDER [--epsg CODE] [--antenna X,Y,Z] [--gps-topic TOPIC]\n"
    "                              [--units UNITS]\n"
    "       lio-sam-offline adjust MAP --out FOLDER [--control POINTS.csv] [--epsg CODE] [--units UNITS]\n"
    "       lio-sam-offline move-to-control MAP --out FOLDER [--control POINTS.csv] [--epsg CODE] [--units UNITS]\n"
    "       lio-sam-offline localize MAP --out FOLDER --control POINTS.csv [--source POINTS.csv] [--scale yes] [--again yes]\n"
    "                              [--epsg CODE] [--units UNITS]   the very last step; see localize --help\n"
    "       lio-sam-offline clean MAP --out FOLDER [--self-box XMIN,XMAX,YMIN,YMAX,ZMIN,ZMAX] [--moving no]\n"
    "       lio-sam-offline merge FIRST SECOND --out FOLDER   one map from two drives over overlapping ground\n"
    "       lio-sam-offline status MAP   which survey steps the map has behind it\n"
    "       lio-sam-offline slam-log MAP --out FILE.csv|.html   the warnings of the run that made the map\n"
    "       lio-sam-offline localize-las IN.las --control TARGETS.csv --source NOW.csv --out OUT.las [--scale yes]\n"
    "                              [--epsg CODE]   the same for a LAS or LAZ file; both CSV files in the file's units\n"
    "       lio-sam-offline report MAP --out REPORT.html [--bag BAG] [--antenna X,Y,Z] [--gps-topic TOPIC]\n"
    "                              [--project TEXT] [--client TEXT] [--surveyor TEXT] [--notes TEXT] [--units UNITS]\n"
    "                              [--survey-accuracy HORIZONTAL,HEIGHT] [--reference REFERENCE, with its options]\n"
    "                              [--point-errors ERRORS.csv]\n"
    "       lio-sam-offline export MAP --out FILE.las|.ply|.pcd [--epsg CODE] [--only-z LOW,HIGH] [--without-z LOW,HIGH]\n"
    "                              [--units UNITS]\n"
    "       lio-sam-offline export MAP --out PATH.csv|.sbet|.tum|.dxf|.kml|.geojson [--positions keyframes|scans|PER_SECOND]\n"
    "                              [--close-outline yes] [--epsg CODE] [--units UNITS]\n"
    "       lio-sam-offline export MAP --out LINES.dxf --control-lines yes [--epsg CODE] [--units UNITS]\n"
    "       lio-sam-offline compare MAP REFERENCE [--out DIFFERENCES.csv] [--fit yes] [REFERENCE OPTIONS]\n"
    "       lio-sam-offline correct MAP REFERENCE --out FOLDER [--accuracy LENGTH] [REFERENCE OPTIONS]\n"
    "       lio-sam-offline convert TRAJECTORY --out PATH.csv|.sbet|.tum|.dxf|.kml|.geojson [--epsg CODE] [--units UNITS]\n"
    "                              [--clock CLOCK] [--accuracy-file FILE]\n"
    "       lio-sam-offline topics FILE [--sensor MODEL | --config PARAMS.yaml] --out FOLDER\n"
    "                              what a recording, LAS, PLY, PCD or pcap file holds, and where it disagrees with the\n"
    "                              settings, in FOLDER/ROSTOPICS.md\n"
    "       lio-sam-offline audit MAP [--out TRAIL.html|.csv] [--recording BAG] [--file FILE] [--expect FINGERPRINT]\n"
    "                              checks what was done to the map; ends with 3 if something is wrong\n"
    "       lio-sam-offline seal MAP FILE... --out SIGNATURE.txt --surveyor NAME --psm NUMBER --description TEXT\n"
    "                              [--business TEXT]   a signature file for the FILEs, and a page to print, sign and seal\n"
    "       lio-sam-offline check-seal SIGNATURE.txt [--expect SHA256]   ends with 3 if a file is not as it was sealed\n"
    "       lio-sam-offline certifying-map FOLDER --out OUT    check submitted maps (ASPRS 2024, NSSDA) and write reports\n"
    "       lio-sam-offline systems TEXT                       list coordinate systems, by name, place or code\n"
    "       lio-sam-offline sensors                            list the models\n"
    "       lio-sam-offline settings MODEL --out PARAMS.yaml   write a model's settings to a file, to change them\n"
    "REFERENCE: a trajectory file (SBET, RTKLIB .pos, NMEA, CSV, TUM), another map, or a recording with GPS\n"
    "REFERENCE OPTIONS: [--antenna X,Y,Z] [--time-offset SECONDS|auto] [--clock unix|gps|gps-week|utc-week] [--epsg CODE]\n"
    "                   [--units UNITS] [--accuracy-file FILE] [--gps-topic TOPIC]\n"
    "Commands that change a map, export or seal also take [--by NAME] and [--reason TEXT], for its audit trail.\n"
    "UNITS: meters, us-survey-feet, or system (those of the coordinate system)\n"
    "LENGTH, --antenna, --self-box and --survey-accuracy are in the map's unit\n";

constexpr const char* kLocalizeHelp =
    "usage: lio-sam-offline localize MAP --out FOLDER --control POINTS.csv [options]\n"
    "The very last step, after all adjustments: turns the finished map about the vertical, shifts it and, if asked,\n"
    "scales it horizontally, so that its points get the coordinates that they must have. It is never tilted.\n"
    "MAP is left as it is; the localized map is written to FOLDER.\n"
    "  --control POINTS.csv  the coordinates to be: name,x,y,z[,use]. Leave z blank for a horizontal point; use is\n"
    "                        control, horizontal, vertical (height only) or check (not used, to test the result)\n"
    "  --source POINTS.csv   where points are in MAP now, name,x,y,z, for those that are not placed as landmarks\n"
    "  --scale yes           also solve for a horizontal scale; takes 3 points with x and y, without it 2\n"
    "  --again yes           localize a map that already has been\n"
    "  --epsg CODE           the system of the --control points, if it is a named one other than the map's\n"
    "  --units UNITS         of the --control file: meters, us-survey-feet or system. --source is in the map's unit\n"
    "  --by NAME, --reason TEXT   for the audit trail\n";

volatile std::sig_atomic_t interrupted = 0;

Config load(const std::string& path) {
  Config config = loadConfig(path);
  for (const auto& key : config.unknownKeys)
    std::fprintf(stderr, "warning: %s: unknown setting '%s'\n", path.c_str(), key.c_str());
  return config;
}

int info(const std::string& bag, const Config& config) {
  const BagSummary s = summarizeBag(bag, config);
  if (const auto files = recordingFiles(bag); files.size() > 1) {
    std::printf("one recording in %zu files:\n", files.size());
    for (const auto& f : files) std::printf("  %s\n", f.c_str());
  }
  std::printf(
      "lidar scans: %zu (%zu points, rings 0-%d, up to %.3f s per scan)\nIMU samples: %zu\nGNSS fixes: %zu\nlidar span: %.1f s\n",
      s.scans, s.points, s.maxRing, s.maxPointTime, s.imuSamples, s.fixes.size(), s.lidarSpan);
  return 0;
}

using Options = std::map<std::string, std::string>;

std::string get(const Options& options, const char* name) {
  const auto it = options.find(name);
  return it == options.end() ? "" : it->second;
}

AuditNote noteOf(const Options& options, const std::string& step, const std::string& details, std::vector<AuditFile> files = {}) {
  return {step, details, get(options, "--reason"), get(options, "--by"), std::move(files), {}};
}

// Adds a step to the trail in the folder of the map, which itself did not change.
void keepExport(const std::string& path, AuditTrail trail, const Options& options, const std::string& step,
                const std::string& details, std::vector<AuditFile> files) {
  std::string problem = "it is not a map folder";
  if (std::filesystem::is_directory(path)) {
    if (trail.empty()) trail = readTrail(path);
    record(trail, noteOf(options, step, details, std::move(files)));
    problem = addToFolder(trail, path);
  }
  if (!problem.empty()) std::fprintf(stderr, "note: not in the audit trail of %s: %s\n", path.c_str(), problem.c_str());
}

int process(const std::string& bag, const Config& config, const std::string& out, const Options& options) {
  checkOutputFolder(out);  // before the long part
  std::signal(SIGINT, [](int) {
    interrupted = 1;
    std::signal(SIGINT, SIG_DFL);  // a second Ctrl-C stops at once
  });
  using Clock = std::chrono::steady_clock;
  const auto begin = Clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(Clock::now() - begin).count(); };
  const bool terminal = lio_sam_offline::platform::stderrIsTerminal();
  double nextReport = 0;

  auto files = std::async(std::launch::async, [&] { return fingerprint(bag); });  // meanwhile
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

  Map map = toMap(mapper);
  record(map.audit,
         noteOf(options, "run",
                "Mapped the recording on the command line: " + std::to_string(mapper.mapped()) + " scans, " +
                    std::to_string(mapper.keyframes().size()) + " positions, " + std::to_string(mapper.loops().size()) +
                    " loops closed" + (interrupted ? ", stopped early" : "") + ". Settings: " + settingsLine(config),
                files.get()));
  saveMap(map, out);
  try {  // what the recording holds beside the settings; the map is saved without it
    writeRosTopics(bag, &config, out);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "note: ROSTOPICS.md not written: %s\n", e.what());
  }
  try {  // the settings it used, by sensor
    writeRunConfig(map, out);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "note: RUN-Config.md not written: %s\n", e.what());
  }
  std::printf("scans mapped: %zu\nscans skipped: %zu\nkeyframes: %zu\nloops closed: %zu\ntime: %.1f s\nmap: %s\n",
              mapper.mapped(), mapper.skipped(), mapper.keyframes().size(), mapper.loops().size(), elapsed(), out.c_str());
  std::printf("%s\n", describe(mapper.slamLog()).c_str());
  if (const auto text = describe(mapper.misclosure(), unitOf(config.units, 0)); !text.empty()) std::printf("%s\n", text.c_str());
  if (const auto& k = mapper.keyframes(); !k.empty()) {
    const double apart = (k.back().pose.transform().translation() - k.front().pose.transform().translation()).norm();
    if (const auto text = describeGap(mapper.misclosure(), apart, unitOf(config.units, 0)); !text.empty())
      std::printf("%s\n", text.c_str());
  }
  if (const auto& e = mapper.misclosure(); e.worthSpreading())
    std::printf("to spread it along the path, run again with misclosureDistribute: true and misclosure: [%.4f, %.4f, %.4f]\n",
                e.error.x(), e.error.y(), e.error.z());
  if (const auto text = describe(mapper.forcedClosure()); !text.empty()) std::printf("%s\n", text.c_str());
  return interrupted ? 130 : 0;
}

int epsgOf(const Options& options) {
  const std::string text = get(options, "--epsg");
  if (text.empty() || text == "auto") return 0;
  if (text.size() > 6 || text.find_first_not_of("0123456789") != std::string::npos)
    throw std::runtime_error("--epsg: '" + text + "' is not a number such as 32619, or auto");
  return std::stoi(text);
}

// Meters in one of the map's unit: lengths typed as options are in that unit.
double unitOfMap(const Map& map) { return unitOf(map.units, map.epsg).meters; }

Eigen::Vector3d antennaOf(const Options& options, const Map& map) {
  Eigen::Vector3d at = Eigen::Vector3d::Zero();
  const std::string text = get(options, "--antenna");
  char extra;
  if (!text.empty() && std::sscanf(text.c_str(), "%lf,%lf,%lf%c", &at.x(), &at.y(), &at.z(), &extra) != 3)
    throw std::runtime_error("--antenna: expected three numbers in the map's unit, such as 0,0,0.35");
  return at * unitOfMap(map);
}

std::vector<GnssFix> readFixes(const std::string& bag, const Options& options) {
  std::vector<GnssFix> fixes;
  BagHandlers h;
  h.gnssTopic = get(options, "--gps-topic");
  h.onGnss = [&](const GnssFix& f) { fixes.push_back(f); };
  readBag(bag, h);
  return fixes;
}

// --units says what is in the files read. A map's own unit comes from its source and is not converted.
Units statedUnits(const Options& options) {
  return options.count("--units") ? unitsFrom(get(options, "--units")) : Units::System;
}
void checkUnits(const Options& options, const Map& map) { requireUnit(map, statedUnits(options)); }

void print(const GpsFit& f, const LengthUnit& unit) {
  const char* m = unit.label;
  std::printf(
      "GPS: %zu positions compared, %zu used\n     horizontal median %.2f %s, 95%% within %.2f %s, largest %.2f %s\n     height median %.2f %s\n",
      f.compared, f.used, f.horizontalMedian / unit.meters, m, f.horizontal95 / unit.meters, m, f.horizontalMax / unit.meters, m,
      f.verticalMedian / unit.meters, m);
}

std::string antennaText(const Eigen::Vector3d& at, const LengthUnit& u) {
  return format("%.3f, %.3f, %.3f %s", at.x() / u.meters, at.y() / u.meters, at.z() / u.meters, u.label);
}

int placeWithGps(const std::string& map, const std::string& bag, const Options& options) {
  const std::string out = get(options, "--out");
  checkOutputFolder(out);
  Map from = openMap(map);
  auto result = georeference(from, readFixes(bag, options), epsgOf(options), antennaOf(options, from));
  checkUnits(options, result.map);
  const Eigen::Vector3d antenna = antennaOf(options, from);
  result.map.audit = from.audit;
  record(result.map.audit,
         noteOf(options, "gps",
                "Turned and shifted onto the GPS of the recording, in EPSG:" + std::to_string(result.map.epsg) + ", antenna at " +
                    antennaText(antenna, unitOf(result.map.units, result.map.epsg)),
                fingerprint(bag)),
         &from, &result.map);
  saveMap(result.map, out);
  std::printf("coordinate system: %s (EPSG:%d)\n", crsName(result.map.epsg).c_str(), result.map.epsg);
  const LengthUnit unit = unitOf(result.map.units, result.map.epsg);
  std::printf("units: %s\n", unit.name);
  print(result.fit, unit);
  std::printf("map: %s\n", out.c_str());
  return 0;
}

// The map, with the surveyed coordinates of --control if there is one.
Map openWithControl(const std::string& path, const Options& options) {
  const std::string control = get(options, "--control");
  Map map = openMap(path);
  if (control.empty()) checkUnits(options, map);
  if (!control.empty()) {
    const Map before = map;
    importControl(map, control, epsgOf(options),
                  options.count("--units") ? statedUnits(options) : unitsToRead(map, epsgOf(options)));
    record(map.audit, noteOf(options, "landmarks", describeLandmarkChange(before, map), fingerprint(control)));
  } else if (options.count("--epsg"))
    throw std::runtime_error("--epsg says which system the --control points are in; without them, use export or georeference");
  return map;
}

int moveWhole(const std::string& path, const Options& options) {
  const std::string out = get(options, "--out");
  checkOutputFolder(out);
  const Map before = openWithControl(path, options);
  WholeMove m = moveToControl(before);
  m.map.audit = before.audit;
  record(m.map.audit, noteOf(options, "move-whole", describe(m)), &before, &m.map);
  saveMap(m.map, out);
  const LengthUnit u = unitOf(m.map.units, m.map.epsg);
  if (m.map.epsg != 0) std::printf("coordinate system: %s (EPSG:%d)\n", crsName(m.map.epsg).c_str(), m.map.epsg);
  if (m.points.empty() || !m.points[0].before)
    std::printf("the map now has the coordinates of its control points\n");
  else
    std::printf("shifted by %+.3f, %+.3f, height %+.3f %s; %s\n", m.shift.x() / u.meters, m.shift.y() / u.meters,
                m.shift.z() / u.meters, u.label,
                m.turned ? ("turned by " + format("%+.4f", m.turn * 180 / 3.14159265358979323846) + " degrees").c_str()
                         : "not turned: that takes two points");
  std::printf("left at each point, map minus survey, in %s:\n%-16s %9s %9s %9s %11s\n", u.name, "", "east", "north", "height",
              "horizontal");
  for (const auto& p : m.points) {
    const auto& l =
        *std::find_if(m.map.landmarks.begin(), m.map.landmarks.end(), [&](const auto& x) { return x.name == p.name; });
    std::printf("%-16s %9.3f %9.3f %9s %11.3f%s\n", p.name.c_str(), p.after.x() / u.meters, p.after.y() / u.meters,
                l.hasHeight ? format("%.3f", p.after.z() / u.meters).c_str() : "-", p.after.head<2>().norm() / u.meters,
                !p.horizontal && !p.height ? "  (check point)"
                : !p.height && l.hasHeight ? "  (horizontal only)"
                : !p.horizontal            ? "  (height only)"
                                           : "");
  }
  if (m.farEnd > kFarEndNoticeable)
    std::printf("note: the points are close together for a path this long: %.2f %s at one of them means %.2f %s at the far end\n",
                0.05 / u.meters, u.label, m.farEnd / u.meters, u.label);
  std::printf("map: %s\n", out.c_str());
  return 0;
}

int localizeMap(const std::string& path, const Options& options) {
  const std::string out = get(options, "--out"), control = get(options, "--control"), source = get(options, "--source");
  for (const char* name : {"--scale", "--again"})
    if (options.count(name) && get(options, name) != "yes")
      throw std::runtime_error(std::string(name) + ": only yes is possible");
  checkOutputFolder(out);
  Map map = openMap(path);
  LocalizeOptions o;
  o.scale = options.count("--scale") > 0, o.again = options.count("--again") > 0, o.epsg = epsgOf(options);
  // The source points are in the map's coordinates. The targets are the survey's, and their unit becomes the map's.
  const double inMap = unitOf(map.units, map.epsg).meters;
  const Units stated = options.count("--units") ? statedUnits(options) : unitsToRead(map, o.epsg);
  const double meters = unitOf(stated, o.epsg ? o.epsg : map.epsg).meters;
  std::vector<AuditFile> files = fingerprint(control);
  if (!source.empty()) {  // in the map's own coordinates, so in its own unit
    o.sources = readLandmarks(source, inMap);
    files.push_back(fingerprintFile(source));
  }
  const auto targets = readLandmarks(control, meters);
  map.units = unitsAfterControl(stated, o.epsg ? o.epsg : map.epsg);
  const LocalizePlan plan = planLocalization(map, targets, o);
  Map result = applyLocalization(map, plan);
  result.audit = map.audit;
  std::string details = describeLocalization(plan, unitOf(result.units, result.epsg));
  for (auto at = details.find('\n'); at != std::string::npos; at = details.find('\n')) details.replace(at, 1, "; ");
  record(result.audit, noteOf(options, "localize", details, files), &map, &result);
  saveMap(result, out);
  std::fputs(describeLocalization(plan, unitOf(result.units, result.epsg)).c_str(), stdout);
  if (result.epsg != 0) std::printf("coordinate system: %s (EPSG:%d)\n", crsName(result.epsg).c_str(), result.epsg);
  std::printf("map: %s\n", out.c_str());
  return 0;
}

int adjustMap(const std::string& path, const Options& options) {
  const std::string out = get(options, "--out");
  checkOutputFolder(out);
  const Map map = openWithControl(path, options);
  Adjustment result = adjust(map);
  result.map.audit = map.audit;
  record(result.map.audit, noteOf(options, "adjust", describe(result)), &map, &result.map);
  saveMap(result.map, out);
  const LengthUnit u = unitOf(result.map.units, result.map.epsg);
  for (const auto& e : result.errors) {
    const char* part = "";
    for (const auto& l : result.map.landmarks)
      if (l.name == e.name && l.surveyed && l.hasHeight && !l.check && l.horizontal != l.vertical)
        part = l.horizontal ? "  (horizontal only)" : "  (height only)";
    std::printf("%-16s %8.3f %s -> %.3f %s%s\n", e.name.c_str(), e.before / u.meters, u.label, e.after / u.meters, u.label, part);
  }
  for (const auto& l : result.map.landmarks)
    if (const auto e = surveyError(result.map, l); e && l.check)
      std::printf("%-16s %8s    %s %.3f %s  (check point)\n", l.name.c_str(), "",
                  std::string(std::string(u.label).size(), ' ').c_str(), *e / u.meters, u.label);
  if (const auto doubt = doubtfulPoint(map))
    std::printf("check %s: the other points put it %.2f %s from its surveyed position, where about %.2f %s is normal\n",
                doubt->name.c_str(), doubt->distance / u.meters, u.label, doubt->expected / u.meters, u.label);
  std::printf("largest move: %.3f %s\nmap: %s\n", result.largestMove / u.meters, u.label, out.c_str());
  return 0;
}

std::string extensionOf(const std::string& path) {
  std::string e = std::filesystem::path(path).extension().string();
  std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return e;
}

double numberOf(const Options& options, const char* name, double otherwise) {
  const std::string text = get(options, name);
  if (text.empty()) return otherwise;
  double value;
  char extra;
  if (std::sscanf(text.c_str(), "%lf%c", &value, &extra) != 1 || !std::isfinite(value))
    throw std::runtime_error(std::string(name) + ": '" + text + "' is not a number");
  return value;
}

int rebuild(const std::string& path, const std::string& bag, const Config& config, const Options& options) {
  const std::string out = get(options, "--out"), scans = get(options, "--scans");
  RebuildOptions o;
  if (!scans.empty() && scans != "all" && scans != "keyframes") throw std::runtime_error("--scans: expected all or keyframes");
  o.everyScan = scans != "keyframes";
  checkOutputFolder(out);
  const Map map = openMap(path);
  if (options.count("--spacing")) o.spacing = numberOf(options, "--spacing", 0) * unitOfMap(map);
  checkRebuild(o);
  using Clock = std::chrono::steady_clock;
  const auto begin = Clock::now();
  const auto elapsed = [&] { return std::chrono::duration<double>(Clock::now() - begin).count(); };
  const bool terminal = lio_sam_offline::platform::stderrIsTerminal();
  double nextReport = 0;
  auto files = std::async(std::launch::async, [&] { return fingerprint(bag); });  // meanwhile
  Rebuilt r = rebuildMap(map, bag, config, o, [&](const RebuildProgress& p) {
    if (elapsed() >= nextReport) {
      nextReport = elapsed() + (terminal ? 0.5 : 10);
      std::fprintf(stderr, "%s%zu/%zu scans, %zu points, %.0f s%s", terminal ? "\r" : "", p.scansRead, p.scansTotal, p.points,
                   elapsed(), terminal ? " " : "\n");
    }
    return true;
  });
  if (terminal) std::fprintf(stderr, "\n");
  r.map.audit = map.audit;
  record(r.map.audit, noteOf(options, "rebuild", describe(r) + ". Settings: " + settingsLine(config), files.get()));
  saveMap(r.map, out);
  std::printf("scans used: %zu\n", r.scans);
  if (r.missing > 0) std::printf("scans of the path that are not in the recording, or without IMU data: %zu\n", r.missing);
  std::printf("points: %zu of %zu measured; the map before had %zu\ntime: %.1f s\nmap: %s\n", r.map.cloud->size(), r.measured,
              map.cloud->size(), elapsed(), out.c_str());
  return 0;
}

TrackFileOptions fileOptions(const Options& options) {
  TrackFileOptions o;
  o.epsg = epsgOf(options);
  o.accuracy = get(options, "--accuracy-file");
  if (options.count("--units")) o.units = unitsFrom(get(options, "--units"));
  if (options.count("--clock")) o.clock = clockFrom(get(options, "--clock"));
  return o;
}

void print(const std::vector<std::string>& notes) {
  for (const auto& n : notes) std::fprintf(stderr, "note: %s\n", n.c_str());
}

Track readReference(const std::string& path, const Options& options) {
  namespace fs = std::filesystem;
  const std::string e = extensionOf(path);
  Track t = e == ".bag" || e == ".db3" || e == ".mcap" || (fs::is_directory(path) && fs::exists(fs::path(path) / "metadata.yaml"))
                ? trackOf(readFixes(path, options))
                : readTrack(path, fileOptions(options));
  print(t.notes);
  return t;
}

double offsetOf(const Map& map, const Track& reference, const Options& options) {
  if (get(options, "--time-offset") != "auto") return numberOf(options, "--time-offset", 0);
  const TimeOffset o = findTimeOffset(map, reference, antennaOf(options, map));
  if (!o.certain)
    throw std::runtime_error("the time offset cannot be told from the shapes of the two paths; give it as a number");
  const LengthUnit u = unitOf(map.units, map.epsg);
  std::printf("time offset: %.3f s (typical distance %.2f %s with it, %.2f %s without)\n", o.seconds, o.after / u.meters, u.label,
              o.before / u.meters, u.label);
  return o.seconds;
}

int report(const std::string& path, const Options& options) {
  Map map = openMap(path);
  if (!options.count("--reference")) checkUnits(options, map);  // with one, --units says what that file is in
  ReportDetails d;
  d.project = get(options, "--project"), d.client = get(options, "--client"), d.surveyor = get(options, "--surveyor"),
  d.notes = get(options, "--notes");
  const std::string bag = get(options, "--bag");
  // Names only: the report may go to a client.
  const auto nameOf = [](const std::string& p) { return std::filesystem::path(p + "/").parent_path().filename().string(); };
  d.map = nameOf(path);
  if (!bag.empty()) d.recording = nameOf(bag);
  if (!bag.empty()) d.gps = compareWithGps(map, readFixes(bag, options), antennaOf(options, map));
  if (const std::string other = get(options, "--reference"); !other.empty()) {
    const Track track = readReference(other, options);
    d.comparison = compare(map, referenceFor(map, track, {offsetOf(map, track, options), 5}), {antennaOf(options, map), false});
    d.reference = nameOf(other), d.referenceSystem = convertedFrom(track, map);
  }
  if (const std::string text = get(options, "--survey-accuracy"); !text.empty()) {
    char extra;
    if (std::sscanf(text.c_str(), "%lf,%lf%c", &d.surveyHorizontal, &d.surveyHeight, &extra) != 2 ||
        !(d.surveyHorizontal >= 0 && d.surveyHeight >= 0))
      throw std::runtime_error("--survey-accuracy: expected two numbers in the map's unit, such as 0.010,0.015");
    d.surveyHorizontal *= unitOfMap(map), d.surveyHeight *= unitOfMap(map);
  }
  try {
    d.doubt = doubtfulPoint(map);
  } catch (const std::exception&) {  // only a hint
  }
  d.written = std::time(nullptr);
  const std::string errors = get(options, "--point-errors");
  if (!errors.empty() && pointErrors(map).empty())
    throw std::runtime_error(
        "--point-errors: this map has no surveyed points, or is not in survey coordinates; place some and adjust it");
  writeReport(map, d, get(options, "--out"));
  std::vector<AuditFile> files = {fingerprintFile(get(options, "--out"))};
  if (!errors.empty()) writePointErrors(map, errors), files.push_back(fingerprintFile(errors));
  keepExport(path, map.audit, options, "export",
             errors.empty() ? "Survey report" : "Survey report, and errors at surveyed points", files);
  return 0;
}

int compareWith(const std::string& path, const std::string& other, const Options& options) {
  const Map map = openPath(path);
  const Track track = readReference(other, options);
  const Reference reference = referenceFor(map, track, {offsetOf(map, track, options), 5});
  if (options.count("--fit") && get(options, "--fit") != "yes") throw std::runtime_error("--fit: only yes is possible");
  const Comparison c = compare(map, reference, {antennaOf(options, map), options.count("--fit") > 0});
  const LengthUnit u = unitOf(map.units, map.epsg);
  std::printf("%zu of %zu positions compared%s\n", c.at.size(), map.trajectory.size(),
              c.fitted ? ", after moving the path onto the reference: this compares shapes" : "");
  std::printf("%-12s %9s %9s %9s %9s %9s\n", u.name, "mean", "median", "RMSE", "95%", "largest");
  const auto line = [](const char* name, const Spread& s, double unit) {
    std::printf("%-12s %9.3f %9.3f %9.3f %9.3f %9.3f\n", name, s.mean / unit, s.median / unit, s.rmse / unit, s.within95 / unit,
                s.largest / unit);
  };
  line("horizontal", c.horizontal, u.meters);
  line("height", c.height, u.meters);
  line("east", c.east, u.meters);
  line("north", c.north, u.meters);
  line("along", c.along, u.meters);
  line("across", c.across, u.meters);
  if (c.horizontal.median > 10000)
    std::printf("They are far apart: is this the same place, and are the coordinate system and unit right?\n");
  if (reference.attitude) line("heading, deg", c.heading, 3.14159265358979323846 / 180);
  for (const auto& d : c.drift)
    std::printf("over %.0f %s of path the difference changes by %.3f %s typically, %.3f %s in 95%%\n", d.meters / u.meters,
                u.label, d.change.median / u.meters, u.label, d.change.within95 / u.meters, u.label);
  if (options.count("--out")) writeDifferences(map, c, get(options, "--out"));
  return 0;
}

int correctWith(const std::string& path, const std::string& other, const Options& options) {
  const std::string out = get(options, "--out");
  checkOutputFolder(out);
  const Map map = openMap(path);
  const Track track = readReference(other, options);
  const double sigma = numberOf(options, "--accuracy", 0);
  if (options.count("--accuracy") && !(sigma > 0)) throw std::runtime_error("--accuracy: must be more than 0");
  Corrected c =
      correct(map, track, {antennaOf(options, map), offsetOf(map, track, options), sigma * unitOfMap(map), epsgOf(options)});
  c.map.audit = map.audit;
  record(c.map.audit, noteOf(options, "reference", describe(c), fingerprint(other)), &map, &c.map);
  saveMap(c.map, out);
  const LengthUnit u = unitOf(c.map.units, c.map.epsg);
  if (c.placed) std::printf("coordinate system: %s (EPSG:%d)\n", crsName(c.map.epsg).c_str(), c.map.epsg);
  std::printf("reference: %zu positions used, %zu contradicting the rest left out; accuracy taken as %.3f %s\n", c.used,
              c.rejected, c.sigma / u.meters, u.label);
  const auto at = [&](std::size_t k) { return c.map.trajectory[k].time - c.map.trajectory[0].time; };
  for (const auto& [first, last] : c.leftOut)
    std::printf("  left out: positions %zu to %zu, %.0f to %.0f s from the start\n", first, last, at(first), at(last));
  std::vector<double> flat, up;
  for (const auto& a : c.map.accuracy) flat.push_back(a.position.head<2>().norm()), up.push_back(a.position.z());
  std::printf(
      "largest move: %.3f %s\nestimated accuracy of the path (one standard deviation): horizontal %.3f %s, height %.3f %s typically\nmap: %s\n",
      c.largestMove / u.meters, u.label, spreadOf(flat).median / u.meters, u.label, spreadOf(up).median / u.meters, u.label,
      out.c_str());
  return 0;
}

int convert(const std::string& path, const Options& options) {
  TrackFileOptions o = fileOptions(options);
  Track t = readTrack(path, o);
  // A place on Earth can go into any system, so --epsg then says which one is wanted.
  if (o.epsg != 0 && t.frame != Track::Local) t = inGrid(t, o.epsg);
  print(t.notes);
  for (const auto& f : writeTrack(t, get(options, "--out"), o.units))
    std::printf("%zu positions: %s\n", t.points.size(), f.c_str());
  return 0;
}

Sampling samplingOf(const Options& options) {
  const std::string text = get(options, "--positions");
  if (text.empty() || text == "keyframes") return {};
  if (text == "scans") return {Sampling::EveryScan, 0};
  return {Sampling::FixedRate, numberOf(options, "--positions", 0)};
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
    throw std::runtime_error(std::string(name) + ": expected two elevations, such as 10,25.5 or 10, or ,25.5");
  return r;
}

int exportTo(const std::string& path, const Options& options) {
  const std::string out = get(options, "--out");
  const ElevationFilter filter{elevationsOf(options, "--only-z"), elevationsOf(options, "--without-z")};
  const auto& formats = trackFormats();
  const bool track = std::any_of(formats.begin(), formats.end(), [&](const auto& f) { return extensionOf(out) == f.extension; });
  if (track && (filter.only || filter.without))
    throw std::runtime_error("--only-z and --without-z are for the map's points; " + extensionOf(out) + " files hold the path");
  if (!track && options.count("--positions"))
    throw std::runtime_error("--positions is for files that hold the path, such as .csv");
  const bool closed = options.count("--close-outline") > 0;
  if (closed && get(options, "--close-outline") != "yes") throw std::runtime_error("--close-outline: only yes is possible");
  if (closed && !drawsLine(out)) throw std::runtime_error("--close-outline is for .dxf, .kml and .geojson files");
  const bool control = options.count("--control-lines") > 0;
  if (control && get(options, "--control-lines") != "yes") throw std::runtime_error("--control-lines: only yes is possible");
  if (control && extensionOf(out) != ".dxf") throw std::runtime_error("--control-lines writes a .dxf file");
  if (control && (closed || options.count("--positions")))
    throw std::runtime_error("--control-lines draws the keyframes; leave out --positions and --close-outline");
  Map map = track ? openPath(path) : openMap(path);
  if (const int epsg = epsgOf(options)) {
    if (!map.origin)
      throw std::runtime_error(
          "this map is not in survey coordinates yet, so it has no coordinate system; use georeference or adjust first");
    if (map.epsg != 0 && map.epsg != epsg)
      throw std::runtime_error("this map is in EPSG:" + std::to_string(map.epsg) +
                               "; to change that, use georeference with the other code");
    if (map.epsg == 0) map.units = unitsAfterSystem(map, epsg);
    map.epsg = epsg;
  }
  if (track && !std::filesystem::is_directory(path) && options.count("--units"))
    map.units = statedUnits(options);  // a path file has no map: this is what to write
  else
    checkUnits(options, map);
  if (control) {
    const ControlLines n = writeControlLines(map, out);
    std::printf("%zu lead lines, %zu differences, %zu loop closures: %s\n", n.leads, n.differences, n.loops, out.c_str());
    if (n.preview) std::printf("the differences are what adjust would correct; the map has not been adjusted yet\n");
    if (n.leads > 0 && n.differences == 0) std::printf("for differences, place at least two surveyed control points\n");
    keepExport(path, map.audit, options, "export", "Control and lead lines, " + describeFrame(map), {fingerprintFile(out)});
    return 0;
  }
  if (track) {
    const Track t = trackOf(map, samplingOf(options));
    print(t.notes);
    std::vector<AuditFile> files;
    for (const auto& f : writeTrack(t, out, map.units, closed)) {
      std::printf("%zu positions: %s\n", t.points.size(), f.c_str());
      files.push_back(fingerprintFile(f));
    }
    keepExport(path, map.audit, options, "export",
               "Path: " + std::to_string(t.points.size()) + " positions, " + describeFrame(map), files);
    return 0;
  }
  const Map clipped = clip(map, filter);
  exportMap(clipped, out);
  keepExport(path, map.audit, options, "export", "Points of the map: " + describePoints(map, clipped, filter),
             {fingerprintFile(out)});
  std::printf("units: %s\n", unitOf(map.units, map.epsg).name);
  if (const auto shift = shiftOf(map); shift && out.compare(std::max<std::size_t>(out.size(), 4) - 4, 4, ".las") != 0)
    std::printf("for full coordinates, add %.3f, %.3f, %.3f\n", shift->x(), shift->y(), shift->z());
  if (filter.only || filter.without) std::printf("points: %zu of %zu\n", clipped.cloud->size(), map.cloud->size());
  return 0;
}

// 0 if nothing is wrong with the trail, 3 if something is.
int audit(const std::string& path, const Options& options) {
  const AuditTrail trail = readTrail(path);
  if (trail.empty()) throw std::runtime_error(path + ": this map has no audit trail");
  auto problems = checkTrail(trail);
  for (auto& p : checkFiles(trail, path)) problems.push_back(std::move(p));
  const auto steps = trail.steps();
  std::vector<AuditFile> asked;
  if (const std::string bag = get(options, "--recording"); !bag.empty()) asked = fingerprint(bag);
  if (const std::string file = get(options, "--file"); !file.empty()) asked.push_back(fingerprintFile(file));
  for (const auto& f : asked) {
    const auto step = std::find_if(steps.begin(), steps.end(), [&](const AuditStep& s) {
      return std::any_of(s.files.begin(), s.files.end(), [&](const AuditFile& x) { return x.sha256 == f.sha256; });
    });
    if (step == steps.end())
      problems.push_back(f.name + " is not a file that the trail names.");
    else
      std::printf("%s: the same as in step %zu, %s\n", f.name.c_str(), step->number, titleOf(*step).c_str());
  }
  if (const std::string expected = get(options, "--expect"); !expected.empty()) {
    const std::size_t at = stepWith(trail, expected);
    if (at == 0)
      problems.push_back("The expected fingerprint is not in this trail: it is another one, or was written anew or cut off.");
    else
      std::printf("the expected fingerprint is that of step %zu\n", at);
  }
  for (const auto& s : steps) {
    std::string more;
    if (s.step == "export" || s.step == "seal")
      for (const auto& f : s.files) more += (more.empty() ? " " : ", ") + f.name;
    if (!s.reason.empty()) more += ": " + s.reason;
    std::printf("%4zu  %s  %s%s\n", s.number, s.time.c_str(), titleOf(s).c_str(), more.c_str());
  }
  for (const auto n : withoutReason(trail)) std::printf("note: no reason was given for step %zu, an edit by hand\n", n);
  for (const auto& p : problems) std::printf("PROBLEM: %s\n", p.c_str());
  std::printf("%s\nfingerprint: %s\n",
              problems.empty() ? "the trail is whole, and the map's files are those saved last"
                               : "something is wrong with this trail or map",
              trail.fingerprint().c_str());
  if (options.count("--out")) {
    LengthUnit unit = unitOf(Units::Meters, 0);
    try {
      const Map map = openMap(path);
      unit = unitOf(map.units, map.epsg);
    } catch (const std::exception&) {  // a damaged map is when its trail matters most: the problems above say what is wrong
    }
    exportTrail(trail, std::filesystem::path(path + "/").parent_path().filename().string(), problems, true, get(options, "--out"),
                unit);
  }
  return problems.empty() ? 0 : 3;
}

int seal(const std::string& path, const std::vector<std::string>& files, const Options& options) {
  if (!std::filesystem::is_directory(path)) throw std::runtime_error(path + ": is not a map folder");
  const std::string out = get(options, "--out");
  if (std::filesystem::exists(out)) throw std::runtime_error(out + ": exists already, and may be signed; choose another name");
  const AuditTrail trail = readTrail(path);
  const Sealed s =
      sealFiles({get(options, "--surveyor"), get(options, "--psm"), get(options, "--description"), get(options, "--business")},
                files, out, std::filesystem::path(path + "/").parent_path().filename().string(), trail);
  for (const auto& n : notAsExported(trail, s.files)) std::fprintf(stderr, "careful: %s\n", n.c_str());
  std::vector<AuditFile> named = {s.signature};
  named.insert(named.end(), s.files.begin(), s.files.end());
  keepExport(path, trail, options, "seal",
             "Signature file " + s.signature.name +
                 ", first below, and the files that it lists. Sealed only once its page is signed by hand",
             named);
  std::printf("%zu files: %s\nSHA-256 of it: %s\nnot sealed yet: print, sign, date and seal %s\n", s.files.size(), out.c_str(),
              s.signature.sha256.c_str(), s.page.c_str());
  return 0;
}

int checkSealed(const std::string& path, const Options& options) {
  const SealCheck c = checkSeal(path, get(options, "--expect"));
  std::printf("%s, PSM number %s\n%s\n", c.name.c_str(), c.psm.c_str(), c.description.c_str());
  for (const auto& f : c.files) std::printf("  %s\n", f.c_str());
  for (const auto& p : c.problems) std::printf("PROBLEM: %s\n", p.c_str());
  std::printf("%s\nSHA-256 of the signature file: %s\n",
              c.problems.empty() ? "every listed file is as it was" : "something is wrong with these files", c.sha256.c_str());
  if (!options.count("--expect")) std::printf("the files are sealed only if the signed page has the same SHA-256\n");
  return c.problems.empty() ? 0 : 3;
}

int listSystems(std::string text) {
  const auto lower = [](std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    return s;
  };
  text = lower(text);
  std::size_t found = 0;
  for (const auto& s : coordinateSystems()) {
    const std::string code = std::to_string(s.epsg);
    if (lower(s.name + " " + s.area).find(text) == std::string::npos && code != text) continue;
    ++found;
    std::printf("%-6s %-14s %s  [%s]\n", code.c_str(), s.feet ? "US survey feet" : "meters", s.name.c_str(), s.area.c_str());
  }
  if (found == 0) std::fprintf(stderr, "no coordinate system matches\n");
  return found == 0 ? 1 : 0;
}

int run(const std::vector<std::string>& args) {
  std::map<std::string, std::string> options;
  if (args.size() == 1 && args[0] == "sensors") {
    for (const auto& p : presetsWithMine()) std::printf("%-18s %s\n", p.name.c_str(), p.label.c_str());
    return 0;
  }
  if (args.size() < 2) return -1;
  if (args.size() == 2 && args[0] == "localize" && args[1] == "--help") return std::fputs(kLocalizeHelp, stdout), 0;
  if (args[0] == "systems" && args.size() == 2) return listSystems(args[1]);
  const std::size_t first =
      args[0] == "seal"
          ? std::size_t(std::find_if(args.begin() + 2, args.end(), [](const auto& a) { return a.rfind("--", 0) == 0; }) -
                        args.begin())
      : args[0] == "merge" || args[0] == "georeference" || args[0] == "rebuild" || args[0] == "compare" || args[0] == "correct"
          ? 3
          : 2;  // of the options
  if (args.size() < first || (args.size() - first) % 2 != 0) return -1;
  for (std::size_t i = first; i < args.size(); i += 2)
    if (!options.emplace(args[i], args[i + 1]).second) return -1;
  const auto has = [&](const char* name) { return options.count(name) == 1; };
  if (args[0] == "settings" && options.size() == 1 && has("--out")) return saveConfig(presetConfig(args[1]), options["--out"]), 0;
  const auto known = [&](std::set<std::string> names, bool reference = false) {
    if (reference) names.insert({"--antenna", "--time-offset", "--clock", "--epsg", "--units", "--accuracy-file", "--gps-topic"});
    return std::all_of(options.begin(), options.end(), [&](const auto& o) { return names.count(o.first) == 1; });
  };
  const auto only = [&](const std::set<std::string>& names) { return known(names) && has("--out"); };
  if (args[0] == "topics") {
    if (!only({"--out", "--sensor", "--config"}) || (has("--sensor") && has("--config"))) return -1;
    std::optional<Config> settings;  // as given: findTopics() would hide a topic that is not there
    if (has("--config")) settings = load(options["--config"]);
    if (has("--sensor")) settings = presetConfig(options["--sensor"]);
    std::printf("%s\n", writeRosTopics(args[1], settings ? &*settings : nullptr, options["--out"]).c_str());
    return 0;
  }
  if (args[0] == "clean") {
    if (!only({"--out", "--self-box", "--moving", "--by", "--reason"})) return -1;
    CleanOptions clean;
    if (has("--self-box")) {
      std::stringstream text(options["--self-box"]);
      std::string value;
      std::size_t n = 0;
      while (std::getline(text, value, ',') && n < 6) clean.selfBox[n++] = std::stod(value);
      if (n != 6 || std::getline(text, value, ','))
        throw std::runtime_error("--self-box: expected six numbers in the map's unit");
    }
    if (has("--moving")) {
      if (options["--moving"] != "no") throw std::runtime_error("--moving: only no is possible");
      clean.moving = false;
    }
    checkOutputFolder(options["--out"]);
    const Map map = openMap(args[1]);
    for (double& side : clean.selfBox) side *= unitOfMap(map);
    Cleaned done = cleanMap(map, clean);
    record(done.map.audit, noteOf(options, "clean",
                                  "Removed " + std::to_string(done.removed) + " points of " + std::to_string(map.cloud->size())));
    saveMap(done.map, options["--out"]);
    std::printf("removed %zu of %zu points\nmap: %s\n", done.removed, map.cloud->size(), options["--out"].c_str());
    return 0;
  }
  if (args[0] == "status") {
    if (!options.empty()) return -1;
    const Map map = openMap(args[1]);
    static const char* const kStates[] = {"to do", "done", "read it", "not known"};
    const auto steps = surveySteps(map, map.audit);
    for (const auto& s : steps) std::printf("%-10s %s. %s\n", kStates[s.state], s.title.c_str(), s.detail.c_str());
    if (const auto* next = nextStep(steps)) std::printf("next: %s\n", next->title.c_str());
    return 0;
  }
  if (args[0] == "merge") {
    if (!only({"--out", "--by", "--reason"})) return -1;
    checkOutputFolder(options["--out"]);
    Merged done = mergeMaps(openMap(args[1]), openMap(args[2]));
    char apart[64];
    const LengthUnit u = unitOf(done.map.units, done.map.epsg);
    std::snprintf(apart, sizeof apart, "%.3f %s RMS apart over %zu points", done.rms / u.meters, u.label, done.overlap);
    record(done.map.audit, noteOf(options, "merge", "Merged " + args[2] + " into " + args[1] + ", " + apart));
    saveMap(done.map, options["--out"]);
    std::printf("the two are %s where they overlap\nmap: %s\n", apart, options["--out"].c_str());
    return 0;
  }
  if (args[0] == "slam-log") {
    if (!only({"--out"})) return -1;
    exportSlamLog(openMap(args[1]), options["--out"]);
    return 0;
  }
  if (args[0] == "audit") return known({"--out", "--recording", "--file", "--expect"}) ? audit(args[1], options) : -1;
  if (args[0] == "certifying-map") {
    if (!only({"--out"})) return -1;
    const auto summary =
        runCertifyingMap(args[1], options["--out"], [](const std::string& what) { std::printf("%s\n", what.c_str()); });
    std::printf("\n%s\nReports: %s/summary.html\n", summaryCsv(summary).c_str(), options["--out"].c_str());
    return 0;
  }
  if (args[0] == "seal")
    return first > 2 && only({"--out", "--surveyor", "--psm", "--description", "--business", "--by", "--reason"})
               ? seal(args[1], {args.begin() + 2, args.begin() + std::ptrdiff_t(first)}, options)
               : -1;
  if (args[0] == "check-seal") return known({"--expect"}) ? checkSealed(args[1], options) : -1;
  if (args[0] == "compare") return known({"--out", "--fit"}, true) ? compareWith(args[1], args[2], options) : -1;
  if (args[0] == "correct")
    return known({"--out", "--accuracy", "--by", "--reason"}, true) && has("--out") ? correctWith(args[1], args[2], options) : -1;
  if (args[0] == "convert")
    return only({"--out", "--epsg", "--units", "--clock", "--accuracy-file"}) ? convert(args[1], options) : -1;
  if (args[0] == "georeference")
    return only({"--out", "--epsg", "--antenna", "--gps-topic", "--units", "--by", "--reason"})
               ? placeWithGps(args[1], args[2], options)
               : -1;
  if (args[0] == "adjust")
    return only({"--out", "--control", "--epsg", "--units", "--by", "--reason"}) ? adjustMap(args[1], options) : -1;
  if (args[0] == "move-to-control")
    return only({"--out", "--control", "--epsg", "--units", "--by", "--reason"}) ? moveWhole(args[1], options) : -1;
  if (args[0] == "localize")
    return only({"--out", "--control", "--source", "--scale", "--again", "--epsg", "--units", "--by", "--reason"}) &&
                   has("--control")
               ? localizeMap(args[1], options)
               : -1;
  if (args[0] == "localize-las") {
    if (!only({"--out", "--control", "--source", "--scale", "--epsg"}) || !has("--control") || !has("--source") || !has("--out"))
      return -1;
    if (has("--scale") && options["--scale"] != "yes") throw std::runtime_error("--scale: only yes is possible");
    LasLocalizeOptions o;
    o.scale = has("--scale"), o.epsg = epsgOf(options);
    std::fputs(localizeLas(args[1], options["--source"], options["--control"], options["--out"], o).report.c_str(), stdout);
    return 0;
  }
  if (args[0] == "report")
    return only({"--out", "--bag", "--antenna", "--gps-topic", "--project", "--client", "--surveyor", "--notes", "--units",
                 "--survey-accuracy", "--point-errors", "--reference", "--time-offset", "--clock", "--epsg", "--accuracy-file",
                 "--by", "--reason"})
               ? report(args[1], options)
               : -1;
  if (args[0] == "export")
    return only({"--out", "--epsg", "--only-z", "--without-z", "--units", "--positions", "--close-outline", "--control-lines",
                 "--by", "--reason"})
               ? exportTo(args[1], options)
               : -1;
  if (has("--config") == has("--sensor")) return -1;
  const auto settings = [&] {
    if (has("--units") && unitOf(unitsFrom(options["--units"]), 0).meters != 1)
      throw std::runtime_error("a rosbag map is in meters: give survey control or a coordinate system in feet instead");
    Config config = has("--config") ? load(options["--config"]) : presetConfig(options["--sensor"]);
    if (!has("--config")) findTopics(args[args[0] == "rebuild" ? 2 : 1], config);
    if (unitOf(config.units, 0).meters != 1)
      std::fprintf(stderr, "The settings file's units are not used: a rosbag map is in meters.\n");
    config.units = Units::System;
    return config;
  };
  if (args[0] == "rebuild")
    return only({"--out", "--sensor", "--config", "--spacing", "--scans", "--by", "--reason"})
               ? rebuild(args[1], args[2], settings(), options)
               : -1;
  if (args[0] == "info" && options.size() == 1) return info(args[1], settings());
  if (args[0] == "process" && only({"--out", "--sensor", "--config", "--units", "--by", "--reason"}))
    return process(args[1], settings(), options["--out"], options);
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
    // The command, and the name of what it worked on: the log says what was being done, not where the files are.
    ErrorEntry entry{"", "lio-sam-offline", "", e.what()};
    if (argc > 1) entry.where += std::string(" ") + argv[1];
    if (argc > 2 && argv[2][0] != '-')
      entry.about = std::filesystem::path(std::string(argv[2]) + "/").parent_path().filename().string();
    logError(entry);
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
