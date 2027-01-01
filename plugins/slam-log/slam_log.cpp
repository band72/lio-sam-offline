// The SLAM log: its words, its file in the map folder, and the files exported from it.
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "lio_sam_offline/map_io.hpp"
#include "../georeference/coordinates.hpp"
#include "lio_sam_offline/slam_log.hpp"

namespace lio_sam_offline {

namespace {

constexpr const char* kCodes[] = {"imu_restart", "few_features", "weak_geometry", "scan_skipped", "gps_unused", "gps_disagrees"};
constexpr const char* kColumns = "kind,from_ns,to_ns,first_scan,scans,detail";

// One cell of a comma-separated line: details come from error messages, which may hold anything.
std::string cell(std::string text) {
  for (char& c : text)
    if (c == ',' || c == '"')
      c = ';';
    else if (c == '\n' || c == '\r')
      c = ' ';
  return text;
}
std::string escaped(const std::string& text) {
  std::string out;
  for (char c : text)
    if (c == '<')
      out += "&lt;";
    else if (c == '>')
      out += "&gt;";
    else if (c == '&')
      out += "&amp;";
    else
      out += c;
  return out;
}
std::string number(double value, const char* format) {
  char out[64];
  std::snprintf(out, sizeof out, format, value);
  return out;
}
void write(const std::string& path, const std::string& text) {
  std::ofstream out(path, std::ios::binary);
  out << text;
  out.close();
  if (!out) throw std::runtime_error(path + ": cannot be written");
}
std::vector<std::pair<const char*, std::string>> facts(const SlamLog& log) {
  return {{"recording", log.recording}, {"settings", log.settings}, {"version", log.version}, {"made", log.made}};
}

}  // namespace

const char* nameOf(SlamEvent::Kind kind) {
  constexpr const char* names[] = {"IMU restarted", "Too few features", "Weak geometry",
                                   "Scan skipped",  "GPS not used",     "GPS disagrees"};
  return names[kind];
}

const char* whatToDo(SlamEvent::Kind kind) {
  constexpr const char* advice[] = {
      "Check the IMU data and its mounting settings; test this stretch against control.",
      "Not matched to the map, so the position is the IMU's guess. Add control here, or drive past something solid.",
      "Add control near here, or drive this stretch again past something solid.",
      "Check the recording for gaps in the lidar or IMU data.",
      "Check the GPS topic and gpsCovThreshold; the map was made without GPS.",
      "Check the fix here (buildings or trees overhead?) and the antenna offset; test this stretch against control."};
  return advice[kind];
}

void note(SlamLog& log, SlamEvent event) {
  for (auto e = log.events.rbegin(); e != log.events.rend(); ++e)
    if (e->kind == event.kind) {
      if (e->firstScan + e->scans != event.firstScan || event.kind == SlamEvent::ImuRestart) break;
      // A stretch of skipped scans for another reason is another event.
      if (event.kind == SlamEvent::ScanSkipped && e->detail != event.detail) break;
      e->scans += event.scans, e->toNs = event.toNs;
      return;
    }
  log.events.push_back(std::move(event));
}

std::string describe(const SlamLog& log) {
  if (log.events.empty()) return "SLAM warnings: none";
  std::string out = "SLAM warnings: ";
  for (int kind = 0; kind < SlamEvent::kKinds; ++kind) {
    std::size_t events = 0, scans = 0;
    for (const auto& e : log.events)
      if (e.kind == kind) ++events, scans += e.scans;
    if (!events) continue;
    if (out.back() != ' ') out += "; ";
    out += std::string(nameOf(SlamEvent::Kind(kind))) + " " + std::to_string(events) + (events == 1 ? " time (" : " times (") +
           std::to_string(scans) + (scans == 1 ? " scan)" : " scans)");
  }
  return out;
}

SlamPlace placeOf(const Map& map, const SlamEvent& event) {
  SlamPlace place;
  if (map.trajectory.empty()) return place;
  const auto after = std::upper_bound(map.trajectory.begin(), map.trajectory.end(), event.fromNs,
                                      [](std::int64_t t, const TrajectoryPoint& p) { return t < p.timeNs; });
  place.keyframe = after == map.trajectory.begin() ? 0 : std::size_t(after - map.trajectory.begin()) - 1;
  const Eigen::Vector3d at =
      map.trajectory[place.keyframe].position.cast<double>() + map.origin.value_or(Eigen::Vector3d::Zero());
  place.seconds = double(event.fromNs - map.trajectory.front().timeNs) / 1e9;
  place.x = at.x(), place.y = at.y(), place.z = at.z();
  return place;
}

void writeSlamLog(const SlamLog& log, const std::string& path) {
  std::string text;
  for (const auto& [name, value] : facts(log)) text += std::string("# ") + name + ": " + cell(value) + "\n";
  text += std::string(kColumns) + "\n";
  for (const auto& e : log.events)
    text += std::string(kCodes[e.kind]) + "," + std::to_string(e.fromNs) + "," + std::to_string(e.toNs) + "," +
            std::to_string(e.firstScan) + "," + std::to_string(e.scans) + "," + cell(e.detail) + "\n";
  write(path, text);
}

SlamLog readSlamLog(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error(path + ": cannot be read");
  SlamLog log;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line == kColumns) continue;
    if (line[0] == '#') {
      for (auto [name, into] : {std::pair("recording", &log.recording), std::pair("settings", &log.settings),
                                std::pair("version", &log.version), std::pair("made", &log.made)}) {
        const std::string head = std::string("# ") + name + ": ";
        if (line.rfind(head, 0) == 0) *into = line.substr(head.size());
      }
      continue;
    }
    std::vector<std::string> cells;
    for (std::size_t from = 0;;) {
      const auto comma = line.find(',', from);
      cells.push_back(line.substr(from, comma - from));
      if (comma == std::string::npos) break;
      from = comma + 1;
    }
    const auto kind = std::find_if(std::begin(kCodes), std::end(kCodes), [&](const char* c) { return cells[0] == c; });
    if (cells.size() != 6 || kind == std::end(kCodes)) throw std::runtime_error(path + ": not a SLAM log: " + line);
    log.events.push_back({SlamEvent::Kind(kind - std::begin(kCodes)), std::stoll(cells[1]), std::stoll(cells[2]),
                          std::stoul(cells[3]), std::stoul(cells[4]), cells[5]});
  }
  return log;
}

void exportSlamLog(const Map& map, const std::string& path) {
  if (!map.slam)
    throw std::runtime_error("this map has no SLAM log: it was made before there was one, so process the recording again");
  const SlamLog& log = *map.slam;
  std::string extension = std::filesystem::path(path).extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  if (extension != ".csv" && extension != ".html") throw std::runtime_error(path + ": a SLAM log is saved as .csv or .html");
  const double metres = unitOf(map.units, map.epsg).metres;
  const std::string unit = unitOf(map.units, map.epsg).label;
  const auto row = [&](const SlamEvent& e) {
    const SlamPlace p = placeOf(map, e);
    return std::vector<std::string>{
        number(p.seconds, "%.1f"),    std::to_string(e.firstScan),  std::to_string(e.scans),      nameOf(e.kind),  e.detail,
        number(p.x / metres, "%.2f"), number(p.y / metres, "%.2f"), number(p.z / metres, "%.2f"), whatToDo(e.kind)};
  };
  std::string text;
  if (extension == ".csv") {
    for (const auto& [name, value] : facts(log)) text += std::string("# ") + name + ": " + cell(value) + "\n";
    text += "# coordinates in " + unit + "\n# " + cell(describe(log)) + "\n";
    if (log.events.empty()) text += "# no warnings\n";
    text += "time_s,scan,scans,warning,detail,x,y,z,what_to_do\n";
    for (const auto& e : log.events) {
      const auto cells = row(e);
      for (std::size_t i = 0; i < cells.size(); ++i) text += (i ? "," : "") + cell(cells[i]);
      text += "\n";
    }
  } else {
    text =
        "<!DOCTYPE html>\n<meta charset=\"utf-8\">\n<title>SLAM log</title>\n<style>body{font:14px sans-serif;margin:2em}"
        "table{border-collapse:collapse}td,th{border:1px solid #bbb;padding:3px 8px;text-align:left}</style>\n"
        "<h1>SLAM log</h1>\n<table>\n";
    for (const auto& [name, value] : facts(log)) text += std::string("<tr><th>") + name + "<td>" + escaped(value) + "\n";
    text += "<tr><th>coordinates<td>" + escaped(unit) + "\n</table>\n<p>" + escaped(describe(log)) + "</p>\n";
    if (!log.events.empty()) {
      text += "<table>\n<tr><th>Time (s)<th>Scan<th>Scans<th>Warning<th>Detail<th>X<th>Y<th>Z<th>What to do\n";
      for (const auto& e : log.events) {
        text += "<tr>";
        for (const auto& c : row(e)) text += "<td>" + escaped(c);
        text += "\n";
      }
      text += "</table>\n";
    }
  }
  write(path, text);
}

}  // namespace lio_sam_offline
