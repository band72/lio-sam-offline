#include "submittal.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>

#include "board_report.hpp"
#include "lines.hpp"
#include "lio_sam_offline/las.hpp"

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
  if (!line.empty() && line.back() == '\r') line.pop_back();
  return line;
}

bool isMap(const fs::path& dir) { return fs::is_regular_file(dir / "GlobalMap.pcd"); }
// Written by this plugin: not to be taken as handed in.
bool isOutput(const fs::path& dir) {
  return fs::exists(dir / "board-report.html") || firstLine(dir / "summary.csv") == kSummaryHeader;
}

std::vector<fs::path> sorted(const fs::path& dir) {
  std::vector<fs::path> out;
  for (const auto& e : fs::directory_iterator(dir, fs::directory_options::skip_permission_denied)) out.push_back(e.path());
  std::sort(out.begin(), out.end());
  return out;
}

// The folders in `dir` that may be handed in.
std::vector<fs::path> folders(const fs::path& dir) {
  std::vector<fs::path> out;
  for (const auto& p : sorted(dir))
    if (fs::is_directory(p) && !starts(p.filename().string(), ".") && p.filename() != "previous-version" && !isOutput(p))
      out.push_back(p);
  return out;
}

// All files of a submittal, but those of this plugin's output and of replaced versions.
std::vector<fs::path> filesIn(const fs::path& dir, int depth = 0) {
  std::vector<fs::path> out;
  for (const auto& p : sorted(dir))
    if (fs::is_regular_file(p)) out.push_back(p);
  if (depth < 4)
    for (const auto& sub : folders(dir))
      if (!fs::is_symlink(sub)) {
        const auto more = filesIn(sub, depth + 1);
        out.insert(out.end(), more.begin(), more.end());
      }
  return out;
}

// A file that saving a map writes, in a map folder: part of the map, not something handed in beside it.
bool ofTheMap(const fs::path& p) {
  return isMap(p.parent_path()) && std::find(mapFiles().begin(), mapFiles().end(), p.filename().string()) != mapFiles().end();
}

// The surveyed points of a CSV file that lists them; none if it is something else.
std::vector<Landmark> pointsOf(const fs::path& p, double metres) {
  const std::string name = lower(p.filename().string()), head = lower(firstLine(p));
  if (lower(p.extension().string()) != ".csv" || ofTheMap(p)) return {};
  if (!starts(head, "name,") && !has(name, "control") && !has(name, "check")) return {};
  try {
    auto all = readLandmarks(p.string(), metres);
    all.erase(std::remove_if(all.begin(), all.end(), [](const Landmark& l) { return !l.surveyed; }), all.end());
    return all;
  } catch (const std::exception&) {
    return {};
  }
}

// The adjusted map, else one with landmarks, else the last by name. Empty if there is none.
fs::path mapIn(const fs::path& submittal) {
  std::vector<fs::path> maps;
  if (isMap(submittal)) maps.push_back(submittal);
  for (const auto& sub : folders(submittal))
    if (isMap(sub)) maps.push_back(sub);
  if (maps.empty()) return {};
  const auto rank = [](const fs::path& m) {
    return fs::exists(m / "unadjusted.pcd") ? 2 : fs::exists(m / "landmarks.csv") ? 1 : 0;
  };
  fs::path best = maps.front();
  for (const auto& m : maps)
    if (rank(m) >= rank(best)) best = m;
  return best;
}

void readSettings(const fs::path& file, Result& r) {
  if (!fs::exists(file)) return;
  try {
    const auto y = YAML::LoadFile(file.string());
    const auto metres = [&](const char* key) {
      const double value = y[key] ? y[key].as<double>() : 0;
      return value > 0 ? value / 100 : 0;
    };
    if (y["project"]) r.project = y["project"].as<std::string>();
    if (y["surveyor"]) r.surveyor = y["surveyor"].as<std::string>();
    r.criteria = {metres("target_horizontal_cm"), metres("target_vertical_cm"), metres("survey_horizontal_cm"),
                  metres("survey_vertical_cm")};
  } catch (const YAML::Exception& e) {
    r.problems.push_back("board-subs.yaml could not be read, so no target was applied: " + std::string(e.what()));
  }
}

void check(const fs::path& submittal, const fs::path& to, Result& r) {
  const fs::path folder = mapIn(submittal);
  r.map = folder.empty() ? "" : folder == submittal ? "." : folder.filename().string();
  readSettings(submittal / "board-subs.yaml", r);
  r.items = completeness(submittal.string(), folder.string());
  if (folder.empty()) throw std::runtime_error("no map folder (one with GlobalMap.pcd) was found");
  const Map map = openMap(folder.string());

  const double metres = unitOf(map.units, map.epsg).metres;
  std::vector<Landmark> submitted;
  for (const auto& file : filesIn(submittal))
    for (const auto& l : pointsOf(file, metres))
      if (std::none_of(submitted.begin(), submitted.end(), [&](const Landmark& s) { return s.name == l.name; }))
        submitted.push_back(l);
  r.verification = verify(map, submitted, r.criteria);

  const auto make = [&](const char* name, const auto& write) {
    try {
      write((to / name).string());
      r.made.push_back(name);
    } catch (const std::exception& e) {
      r.problems.push_back(std::string(name) + " was not made: " + e.what());
    }
  };
  const Eigen::Vector3d origin = map.origin.value_or(Eigen::Vector3d::Zero());
  make("edges-and-lines.ply", [&](const std::string& path) { writeLines(linesOf(*map.cloud), origin, map.epsg, path); });
  std::size_t edges = 0;
  for (const auto& s : map.sizes) edges += s.corners;
  if (edges > 0 && edges <= map.cloud->size())
    make("edge-points.ply", [&](const std::string& path) { writePoints(*map.cloud, edges, origin, map.epsg, path); });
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
  if (!fs::is_directory(dir)) throw std::runtime_error(folder + " is not a folder");
  const auto subs = folders(dir);
  bool own = isMap(dir);
  if (!own && std::any_of(subs.begin(), subs.end(), isMap))
    for (const auto& p : sorted(dir)) {
      if (!fs::is_regular_file(p)) continue;
      const std::string name = lower(p.filename().string()), ext = lower(p.extension().string());
      own = own || name == "board-subs.yaml" || ext == ".ply" || ext == ".las" || ext == ".laz" || !pointsOf(p, 1).empty();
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
  for (const auto& p : filesIn(root)) {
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

Summary runBoardSubs(const std::string& in, const std::string& out, const std::function<void(const std::string&)>& progress) {
  const fs::path to = fs::absolute(out).lexically_normal();
  if (fs::exists(to) && (!fs::is_directory(to) || !fs::is_empty(to)))
    throw std::runtime_error(out + " already holds files; choose a new or empty folder for the results");
  std::vector<fs::path> all;
  for (const auto& s : submittalsIn(in)) {
    const fs::path path = fs::absolute(s).lexically_normal();
    if (!fs::exists(to) || !fs::equivalent(path, to)) all.push_back(path);
  }
  fs::create_directories(to);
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
