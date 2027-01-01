#include "submittal.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>

#include "area.hpp"
#include "board_report.hpp"
#include "cloud.hpp"
#include "lines.hpp"
#include "lio_sam_offline/audit.hpp"
#include "lio_sam_offline/las.hpp"
#include "measure.hpp"
#include "las_read.hpp"

namespace lio_sam_offline {
namespace {

namespace fs = std::filesystem;

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return s;
}
bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }
bool starts(const std::string& s, const char* part) { return s.rfind(part, 0) == 0; }

std::string firstLine(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::string line;
  std::getline(in, line);
  if (line.rfind("\xEF\xBB\xBF", 0) == 0) line.erase(0, 3);
  if (!line.empty() && line.back() == '\r') line.pop_back();
  return line;
}

// Without throwing: what cannot be looked at is taken as not there.
bool isFile(const fs::path& p) {
  std::error_code ec;
  return fs::is_regular_file(p, ec);
}
bool isFolder(const fs::path& p) {
  std::error_code ec;
  return fs::is_directory(p, ec);
}
bool isMap(const fs::path& dir) { return isFile(dir / "GlobalMap.pcd"); }
// Written by this plugin: not to be taken as handed in.
bool isOutput(const fs::path& dir) { return isFile(dir / kOutputMark) && !isMap(dir); }

std::vector<fs::path> sorted(const fs::path& dir) {
  std::vector<fs::path> out;
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) out.push_back(it->path());
  std::sort(out.begin(), out.end());
  return out;
}

// The folders in `dir` that may be handed in.
std::vector<fs::path> folders(const fs::path& dir) {
  std::vector<fs::path> out;
  for (const auto& p : sorted(dir))
    if (isFolder(p) && !starts(p.filename().string(), ".") && p.filename() != "previous-version" && !isOutput(p))
      out.push_back(p);
  return out;
}

// All files of a submittal, but those of this plugin's output, of replaced versions, and, if `map` is named, of other maps.
std::vector<fs::path> filesIn(const fs::path& dir, const fs::path& map = {}, int depth = 0) {
  std::vector<fs::path> out;
  for (const auto& p : sorted(dir))
    if (isFile(p)) out.push_back(p);
  if (depth < 4)
    for (const auto& sub : folders(dir)) {
      std::error_code ec;
      if (fs::is_symlink(sub, ec) || (!map.empty() && isMap(sub) && sub != map)) continue;
      const auto more = filesIn(sub, map, depth + 1);
      out.insert(out.end(), more.begin(), more.end());
    }
  return out;
}

// What filesIn() leaves out, so that the report can say it.
void skippedIn(const fs::path& root, const fs::path& dir, int depth, std::string& out) {
  for (const auto& p : sorted(dir)) {
    if (!isFolder(p)) continue;
    std::error_code ec;
    const bool link = fs::is_symlink(p, ec);
    if (link || depth >= 4 || starts(p.filename().string(), ".") || p.filename() == "previous-version" || isOutput(p))
      out += (out.empty() ? "" : ", ") + p.lexically_relative(root).string();
    else
      skippedIn(root, p, depth + 1, out);
  }
}

// A file that saving a map writes, in a map folder: part of the map, not something handed in beside it.
bool ofTheMap(const fs::path& p) {
  return isMap(p.parent_path()) && std::find(mapFiles().begin(), mapFiles().end(), p.filename().string()) != mapFiles().end();
}

// The surveyed points of a CSV file that lists them; none if it is something else. `why`: set if it looks like such a
// file and cannot be read.
std::vector<Landmark> pointsOf(const fs::path& p, double meters, std::string* why = nullptr) {
  const std::string name = lower(p.filename().string());
  if (lower(p.extension().string()) != ".csv" || name == kAreaFile || ofTheMap(p)) return {};
  const std::string head = lower(firstLine(p));
  if (!starts(head, "name,") && !has(head, "easting") && !has(name, "control") && !has(name, "check")) return {};
  // The second column of a heading is x: a file with northing first would be read the wrong way round.
  if (const auto comma = head.find(','); comma != std::string::npos) {
    const std::string second = head.substr(comma + 1, head.find(',', comma + 1) - comma - 1);
    if (has(second, "north") || second == "y") {
      if (why) *why = "its columns must be name, easting (x), northing (y), height";
      return {};
    }
  }
  try {
    auto all = readLandmarks(p.string(), meters);
    all.erase(std::remove_if(all.begin(), all.end(), [](const Landmark& l) { return !l.surveyed; }), all.end());
    return all;
  } catch (const std::exception& e) {
    if (why) *why = e.what();
    return {};
  }
}

// The map folders of a submittal: itself, or folders in it.
std::vector<fs::path> mapsIn(const fs::path& submittal) {
  std::vector<fs::path> maps;
  if (isMap(submittal)) maps.push_back(submittal);
  for (const auto& sub : folders(submittal))
    if (isMap(sub)) maps.push_back(sub);
  return maps;
}

// The adjusted map, else one with landmarks, else the last by name. Empty if there is none.
fs::path mapIn(const fs::path& submittal) {
  const auto maps = mapsIn(submittal);
  if (maps.empty()) return {};
  const auto rank = [](const fs::path& m) { return isFile(m / "unadjusted.pcd") ? 2 : isFile(m / "landmarks.csv") ? 1 : 0; };
  fs::path best = maps.front();
  for (const auto& m : maps)
    if (rank(m) >= rank(best)) best = m;
  return best;
}

void readSettings(const fs::path& file, Result& r, CloudOptions& cloud) {
  if (!isFile(file)) return;
  try {
    const auto y = YAML::LoadFile(file.string());
    const auto meters = [&](const char* key) {
      const double value = y[key] ? y[key].as<double>() : 0;
      return value > 0 ? value / 100 : 0;
    };
    if (y["project"]) r.project = y["project"].as<std::string>();
    if (y["surveyor"]) r.surveyor = y["surveyor"].as<std::string>();
    r.criteria = {meters("target_horizontal_cm"), meters("target_vertical_cm"), meters("survey_horizontal_cm"),
                  meters("survey_vertical_cm")};
    // These two are for LAS and LAZ files only.
    if (const auto list = y["corners_and_poles"]) {
      if (list.IsSequence())
        for (const auto& name : list) cloud.corners.insert(name.as<std::string>());
      else if (lower(list.as<std::string>()) == "all")
        cloud.allCorners = true;
      else
        r.problems.push_back("certifying-map.yaml: corners_and_poles must be all, or a list of point names.");
    }
    if (y["height_unit"]) {
      const std::string unit = lower(y["height_unit"].as<std::string>());
      cloud.heightUnit = unit == "m" ? 1 : unit == "ft" ? 0.3048 : unit == "us_survey_foot" ? kUsSurveyFoot : 0;
      if (cloud.heightUnit == 0) r.problems.push_back("certifying-map.yaml: height_unit must be m, ft or us_survey_foot.");
    }
  } catch (const YAML::Exception& e) {
    r.problems.push_back("certifying-map.yaml could not be read, so no target was applied: " + std::string(e.what()));
  }
}

bool isCloud(const fs::path& p) {
  const std::string ext = lower(p.extension().string());
  return ext == ".las" || ext == ".laz";
}

// The surveyed points of all control files; `heights`: what one of their unit of height is in units of x and y.
std::vector<Landmark> submittedPoints(const fs::path& submittal, const fs::path& map, double meters, double heights, Result& r,
                                      std::string* unread = nullptr) {
  std::vector<Landmark> submitted;
  std::map<std::string, std::string> from;  // the file that each point was taken from
  for (const auto& file : filesIn(submittal, map)) {
    const std::string relative = file.lexically_relative(submittal).string();
    std::string why;
    for (auto l : pointsOf(file, meters, &why)) {
      l.surveyed->z() *= heights;
      const auto same = std::find_if(submitted.begin(), submitted.end(), [&](const Landmark& s) { return s.name == l.name; });
      if (same == submitted.end()) {
        submitted.push_back(l), from[l.name] = relative;
        continue;
      }
      if ((*same->surveyed - *l.surveyed).norm() >= 0.001)
        r.problems.push_back(from[l.name] + " and " + relative + " give different coordinates for " + l.name + "; those of " +
                             from[l.name] + " were used.");
      // What was control anywhere cannot check the map, whichever file is read first.
      if (same->check != l.check) {
        r.problems.push_back(l.name + " is given both as control and as check point (" + from[l.name] + ", " + relative +
                             "); it was taken as control.");
        same->check = false;
      }
    }
    // The reader names the file by its full path.
    for (std::size_t at = why.find(file.string()); at != std::string::npos; at = why.find(file.string()))
      why.replace(at, file.string().size(), relative);
    if (why.empty()) continue;
    r.problems.push_back(relative + " could not be read, so its points were not used: " + why);
    if (unread) *unread += (unread->empty() ? "" : ", ") + relative;
  }
  return submitted;
}

// The submittal's approved area into the criteria; `meters`: its unit. Why it cannot be used, if it cannot.
std::string readArea(const fs::path& submittal, double meters, const LengthUnit& shown, Result& r) {
  std::vector<fs::path> named;
  for (const auto& p : sorted(submittal))
    if (lower(p.filename().string()) == kAreaFile) named.push_back(p);
  for (const auto& p : filesIn(submittal))
    if (lower(p.filename().string()) == kAreaFile && p.parent_path() != submittal)
      r.problems.push_back(p.lexically_relative(submittal).string() +
                           " was not used: put the approved area in the submittal folder itself.");
  if (named.empty()) return "";
  if (named.size() > 1) return "there is more than one file of that name";
  if (!isFile(named.front())) return "it is not a file";
  try {
    r.criteria.area = readOutline(named.front().string(), meters);
    r.areaSize = areaText(sizeOf(r.criteria.area), shown);
    return "";
  } catch (const std::exception& e) {
    return e.what();
  }
}

// Said last, after what verify() and judgeCloud() found.
void unusableArea(const std::string& why, Verification& v) {
  if (why.empty()) return;
  if (v.verdict != Verdict::Misses) v.verdict = Verdict::NotVerified;
  v.deficiencies.push_back({std::string(kAreaFile) + " could not be used, so the whole site was judged: " + why + ".", "",
                            "Correct the file, or take it out to have the whole site certified."});
}

// A submittal without a map folder: its LAS and LAZ files are checked.
void checkCloud(const fs::path& submittal, CloudOptions options, Result& r) {
  std::vector<std::string> clouds;
  for (const auto& p : filesIn(submittal))
    if (isCloud(p)) clouds.push_back(p.string());
  if (clouds.empty()) throw std::runtime_error("no map folder (one with GlobalMap.pcd) and no LAS or LAZ file was found");
  r.fromCloud = true;
  for (const auto& c : clouds) r.map += (r.map.empty() ? "" : ", ") + fs::path(c).lexically_relative(submittal).string();
  // The control files are taken to be in the units of the first cloud; their heights in those of the first that states them.
  const LasFrame frame = lasFrame(clouds.front());
  double up = options.heightUnit;
  for (const auto& c : clouds)
    if (const LasFrame f = lasFrame(c); f.verticalStated) {
      up = f.vertical;
      break;
    }
  if (up <= 0) up = frame.vertical;
  const bool feet = std::abs(frame.horizontal - kUsSurveyFoot) < 1e-10;
  const std::string badArea = readArea(submittal, frame.horizontal, unitOf(feet ? Units::UsSurveyFeet : Units::Meters, 0), r);
  options.area = r.criteria.area;
  std::string unread;
  const auto submitted = submittedPoints(submittal, {}, frame.horizontal, up / frame.horizontal, r, &unread);
  CloudMeasure measured = measureCloud(clouds, submitted, options);
  if (!unread.empty())
    measured.blocks.push_back({{"A file of surveyed points could not be read, so it is not known which points are control.",
                                unread, "Correct the file and submit it again."},
                               true,
                               true});
  r.problems.insert(r.problems.end(), measured.notes.begin(), measured.notes.end());
  r.unit = unitOf(measured.map.units, measured.map.epsg);
  r.verification = verify(measured.map, measured.points, r.criteria);
  // Within an approved area, how far the check points spread is judged against the outline, by verify().
  if (!r.criteria.area.empty()) measured.extentX = measured.extentY = 0, r.site = siteOf(measured.spread);
  judgeCloud(measured, r.criteria, r.verification);
  if (!r.criteria.area.empty()) {
    r.areaScanned = scannedShare(measured.within, r.criteria.area);
    judgeScanned(r.verification, r.areaScanned);
  }
  unusableArea(badArea, r.verification);
}

void check(const fs::path& submittal, const fs::path& to, Result& r) {
  std::error_code unreadable;
  fs::directory_iterator(submittal, unreadable);
  if (unreadable) throw std::runtime_error("the folder cannot be read: " + unreadable.message());
  const fs::path folder = mapIn(submittal);
  r.map = folder.empty() ? "" : folder == submittal ? "." : folder.filename().string();
  CloudOptions options;
  readSettings(submittal / "certifying-map.yaml", r, options);
  std::string skipped;
  skippedIn(submittal, submittal, 0, skipped);
  if (!skipped.empty()) r.problems.push_back("Folders that were not looked into: " + skipped + ".");
  r.items = completeness(submittal.string(), folder.string());
  if (folder.empty()) return checkCloud(submittal, options, r);
  const Map map = openMap(folder.string());

  const double meters = unitOf(map.units, map.epsg).meters;
  std::string others;
  for (const auto& m : mapsIn(submittal))
    if (m != folder) others += (others.empty() ? "" : ", ") + (m == submittal ? std::string(".") : m.filename().string());
  if (!others.empty())
    r.problems.push_back("Only the map " + r.map + " was checked, not: " + others +
                         ". If those are separate submittals, give each a folder of its own, with its own files.");

  const std::string badArea = readArea(submittal, meters, unitOf(map.units, map.epsg), r);
  const auto submitted = submittedPoints(submittal, folder, meters, 1, r);
  r.unit = unitOf(map.units, map.epsg);
  r.verification = verify(map, submitted, r.criteria);
  unusableArea(badArea, r.verification);
  if (!r.criteria.area.empty() && map.cloud) {
    const Eigen::Vector3d from = map.origin.value_or(Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector2d> points;
    points.reserve(map.cloud->size());
    for (const auto& p : *map.cloud) points.push_back({from.x() + p.x, from.y() + p.y});
    r.site = siteOf(points);
    r.areaScanned = scannedShare(points, r.criteria.area);
    judgeScanned(r.verification, r.areaScanned);
  }

  const AuditTrail trail = readTrail(folder.string());
  std::string changed;
  for (const auto& list : {checkTrail(trail), checkFiles(trail, folder.string())})
    for (const auto& what : list) changed += (changed.empty() ? "" : " ") + what;
  if (!changed.empty())
    r.verification.deficiencies.push_back({"The map or its audit trail was changed outside the program.", changed,
                                           "Resubmit the map as the program saved it, and say what was changed and why."});

  const auto make = [&](const char* name, const auto& write) {
    try {
      write((to / name).string());
      r.made.push_back(name);
    } catch (const std::exception& e) {
      r.problems.push_back(std::string(name) + " was not made: " + e.what());
    }
  };
  const Eigen::Vector3d origin = map.origin.value_or(Eigen::Vector3d::Zero());
  make("edges-and-lines.ply",
       [&](const std::string& path) { writeLines(linesOf(*map.cloud), origin, map.epsg, path, map.units); });
  std::size_t edges = 0;
  for (const auto& s : map.sizes) edges += s.corners;
  if (edges > 0 && edges <= map.cloud->size())
    make("edge-points.ply", [&](const std::string& path) { writePoints(*map.cloud, edges, origin, map.epsg, path, map.units); });
  if (!map.trajectory.empty()) make("trajectory-adjusted.csv", [&](const std::string& path) { exportTrajectory(map, path); });
  if (!map.unadjusted.empty())
    make("trajectory-before.csv", [&](const std::string& path) {
      Map before = map;
      before.trajectory = map.unadjusted;
      before.accuracy.clear();
      exportTrajectory(before, path);
    });
  if (map.origin) make("cloud.las", [&](const std::string& path) { exportLas(map, path); });
  make("survey-report.html", [&](const std::string& path) {
    ReportDetails details;
    details.project = r.project, details.surveyor = r.surveyor, details.map = folder.filename().string();
    details.surveyHorizontal = r.criteria.surveyH, details.surveyHeight = r.criteria.surveyV;
    writeReport(map, details, path);
  });
}

void writeText(const fs::path& p, const std::string& text) {
  std::ofstream out(p, std::ios::binary);
  out << text;
  out.flush();
  if (!out) throw std::runtime_error("cannot write " + p.string());
}

}  // namespace

std::vector<std::string> submittalsIn(const std::string& folder) {
  const fs::path dir(folder);
  if (!isFolder(dir)) throw std::runtime_error(folder + " is not a folder");
  const auto subs = folders(dir);
  bool own = isMap(dir);
  const bool maps = std::any_of(subs.begin(), subs.end(), isMap);
  // Tiles in a folder of their own, which has no control file as a submittal would.
  const auto holds = [](const fs::path& folder, const auto& what) {
    const auto files = sorted(folder);
    return std::any_of(files.begin(), files.end(), [&](const fs::path& p) { return isFile(p) && what(p); });
  };
  const auto isControl = [](const fs::path& p) { return !pointsOf(p, 1).empty(); };
  const bool tiles = std::any_of(subs.begin(), subs.end(), [&](const fs::path& s) { return holds(s, isCloud); }) &&
                     std::none_of(subs.begin(), subs.end(), [&](const fs::path& s) { return holds(s, isControl); });
  // A cloud and its control files in folders of their own, with no folder holding both.
  bool cloudApart = false, controlApart = false, both = false;
  for (const auto& sub : subs) {
    const auto files = filesIn(sub);
    const bool cloud = std::any_of(files.begin(), files.end(), isCloud);
    const bool control = std::any_of(files.begin(), files.end(), isControl);
    cloudApart = cloudApart || (cloud && !control), controlApart = controlApart || (control && !cloud);
    both = both || (cloud && control);
  }
  own = own || (!maps && !both && cloudApart && controlApart);
  if (!own)
    for (const auto& p : sorted(dir)) {
      if (!isFile(p)) continue;
      const std::string name = lower(p.filename().string()), ext = lower(p.extension().string());
      own = own || isCloud(p) || name == kAreaFile || (name == "certifying-map.yaml" && (maps || !both)) ||
            (maps && (ext == ".ply" || isControl(p))) || (tiles && isControl(p));
    }
  if (own || subs.empty()) return {folder};
  std::vector<std::string> out;
  for (const auto& s : subs) out.push_back(s.string());
  return out;
}

std::vector<Item> completeness(const std::string& folder, const std::string& mapFolder) {
  const fs::path root(folder);
  std::vector<Item> out;
  for (const char* name : {"Control and check points (CSV)", "3D edges and lines (PLY)", "Imagery", "Adjusted trajectory (CSV)",
                           "Trajectory before adjustment (CSV)", "Point cloud (LAS)", "Survey report", "Audit trail",
                           "Datum and metadata statement", "Certification"})
    out.push_back({name, ""});
  const auto found = [&](std::size_t item, const fs::path& p) {
    if (out[item].found.empty()) out[item].found = p.lexically_relative(root).string();
  };
  for (const auto& p : filesIn(root, fs::path(mapFolder))) {
    const std::string name = lower(p.filename().string()), ext = lower(p.extension().string()),
                      in = lower(p.parent_path().filename().string());
    if (name == "audit-trail.csv" && (mapFolder.empty() || p.parent_path() == fs::path(mapFolder))) found(7, p);
    if (ofTheMap(p)) continue;
    if (!pointsOf(p, 1).empty()) found(0, p);
    if (ext == ".ply") {
      std::ifstream file(p, std::ios::binary);
      std::string line;
      for (int i = 0; i < 40 && std::getline(file, line) && line.rfind("end_header", 0) != 0; ++i)
        if (line.rfind("element edge ", 0) == 0 && line.rfind("element edge 0", 0) != 0) found(1, p);
    }
    if ((in == "imagery" || in == "images") &&
        (ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".tif" || ext == ".tiff"))
      found(2, p);
    if (ext == ".csv" && has(name, "before")) found(4, p);
    if (ext == ".csv" && has(name, "trajectory") && has(name, "adjusted") && !has(name, "unadjusted") && !has(name, "before"))
      found(3, p);
    if (ext == ".las" || ext == ".laz") found(5, p);
    if ((ext == ".html" || ext == ".pdf") && has(name, "report")) found(6, p);
    // A recording has a metadata.yaml of its own.
    if ((starts(name, "datum") || starts(name, "metadata")) && name != "metadata.yaml") found(8, p);
    if (starts(name, "certification")) found(9, p);
  }
  return out;
}

Summary runCertifyingMap(const std::string& in, const std::string& out, const std::function<void(const std::string&)>& progress) {
  const fs::path to = fs::absolute(out).lexically_normal();
  if (fs::exists(to) && (!fs::is_directory(to) || !fs::is_empty(to)))
    throw std::runtime_error(out + " already holds files; choose a new or empty folder for the results");
  std::vector<fs::path> all;
  for (const auto& s : submittalsIn(in)) {
    fs::path path = fs::absolute(s).lexically_normal();
    if (!path.has_filename()) path = path.parent_path();  // given with a slash after it
    if (!fs::exists(to) || !fs::equivalent(path, to)) all.push_back(path);
  }
  fs::create_directories(to);
  writeText(to / kOutputMark, "Results written by the program; not a submittal.\n");
  Summary summary;
  for (const auto& submittal : all) {
    Result r;
    r.name = (submittal.has_filename() ? submittal : submittal.parent_path()).filename().string();
    if (progress) progress("Checking " + r.name);
    const fs::path folder = to / r.name;
    fs::create_directories(folder);
    try {
      check(submittal, folder, r);
    } catch (const std::exception& e) {
      r.error = e.what();
    }
    writeText(folder / "board-report.html", boardReport(r));
    summary.results.push_back(std::move(r));
  }
  writeText(to / "summary.csv", summaryCsv(summary));
  writeText(to / "summary.html", summaryHtml(summary));
  return summary;
}

}  // namespace lio_sam_offline
