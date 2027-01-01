#include "track_file.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>

#include "../../src/platform.hpp"
#include "../../src/text_file.hpp"
#include "coordinates.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;
namespace {

using Eigen::Vector3d;

constexpr double kDegree = M_PI / 180, kArcMinute = kDegree / 60;
constexpr double kGpsEpoch = 315964800, kWeek = 604800;
constexpr std::size_t kSbet = 17, kSmrmsg = 10;  // doubles per record

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return s;
}
std::string extensionOf(const std::string& path) { return lower(fs::path(path).extension().string()); }

std::optional<double> numberIn(const std::string& text) {
  double v = 0;
  const char *begin = text.data(), *end = begin + text.size();
  if (begin != end && *begin == '+') ++begin;
  const auto [at, error] = std::from_chars(begin, end, v);  // whatever the language of the computer
  if (error != std::errc() || at != end || begin == end) return std::nullopt;
  return v;
}
double number(const std::string& text) {
  if (const auto v = numberIn(text)) return *v;
  throw std::runtime_error("'" + text + "' is not a number");
}

std::vector<std::string> words(const std::string& line, const char* between = " \t") {
  std::vector<std::string> out;
  for (std::size_t at = 0; (at = line.find_first_not_of(between, at)) != std::string::npos;) {
    const std::size_t end = std::min(line.find_first_of(between, at), line.size());
    out.push_back(line.substr(at, end - at));
    at = end;
  }
  return out;
}

double unixDays(int year, int month, int day) {  // days_from_civil, by Howard Hinnant
  if (year < 1900 || year > 2200 || month < 1 || month > 12 || day < 1 || day > 31)
    throw std::runtime_error("the date " + std::to_string(year) + "-" + std::to_string(month) + "-" + std::to_string(day) +
                             " cannot be");
  year -= month <= 2;
  const int era = (year >= 0 ? year : year - 399) / 400;
  const int yoe = year - era * 400, doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  return double(era) * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}
double gpsToUnix(double gps) {  // seconds since the GPS epoch
  const double t = gps + kGpsEpoch;
  return t - leapSeconds(t - leapSeconds(t));
}

double heading(double yaw) { return std::remainder(M_PI / 2 - yaw, 2 * M_PI); }  // and back: it is its own inverse

// --- SBET ---------------------------------------------------------------------------------------------------------

template <std::size_t N>
std::vector<std::array<double, N>> readRecords(const std::string& path) {
  static_assert(sizeof(double) == 8);
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) throw std::runtime_error(path + ": could not be read");
  const auto size = std::size_t(in.tellg());
  if (size == 0 || size % (N * 8) != 0) throw std::runtime_error(path + ": the file is cut off, or not of this format");
  std::vector<std::array<double, N>> out(size / (N * 8));
  in.seekg(0);
  in.read(reinterpret_cast<char*>(out.data()), std::streamsize(size));  // little-endian, like every computer this runs on
  if (!in) throw std::runtime_error(path + ": could not be read");
  return out;
}

bool looksLikeSbet(const std::string& path) {
  std::error_code error;
  const auto size = fs::file_size(path, error);
  if (error || size == 0 || size % (kSbet * 8) != 0) return false;
  std::ifstream in(path, std::ios::binary);
  std::array<double, kSbet> r;
  in.read(reinterpret_cast<char*>(r.data()), sizeof r);
  return in && std::isfinite(r[0]) && r[0] >= 0 && std::abs(r[1]) <= M_PI / 2 && std::abs(r[2]) <= 2 * M_PI &&
         std::abs(r[3]) < 1e5 && (std::abs(r[1]) > 1e-9 || std::abs(r[2]) > 1e-9);
}

std::string accuracyBeside(const std::string& path) {
  const fs::path p = path;
  std::vector<fs::path> names = {fs::path(p).replace_extension(".smrmsg")};
  std::string name = p.filename().string();
  if (const auto at = lower(name).find("sbet"); at != std::string::npos)  // as POSPac names them
    for (const char* other : {"smrmsg", "SMRMSG"}) names.push_back(p.parent_path() / std::string(name).replace(at, 4, other));
  for (const auto& n : names)
    if (std::error_code error; n != p && fs::is_regular_file(n, error)) return n.string();
  return "";
}

Track readSbet(const std::string& path, std::string accuracy) {
  Track out;
  out.frame = Track::Places;
  out.clock = Clock::GpsWeek;
  for (const auto& r : readRecords<kSbet>(path)) {
    for (const double v : r)
      if (!std::isfinite(v)) throw std::runtime_error(path + ": holds something that is not a number");
    TrackPoint p;
    p.time = r[0];
    p.position = {r[1] / kDegree, std::remainder(r[2] / kDegree, 360), r[3]};
    // The heading is of the wandering platform; its body axes are forward, right and down.
    p.rollPitchYaw = {r[7], -r[8], heading(r[9] - r[10])};
    out.points.push_back(p);
  }
  // From positions alone, such as ours of a GNSS track: zeros, which would be level and heading exactly north.
  out.attitude = std::any_of(out.points.begin(), out.points.end(), [](const auto& p) {
    return p.rollPitchYaw.x() != 0 || p.rollPitchYaw.y() != 0 || p.rollPitchYaw.z() != heading(0);
  });
  const bool found = accuracy.empty();
  if (found) accuracy = accuracyBeside(path);
  if (accuracy.empty()) return out;
  const auto records = readRecords<kSmrmsg>(accuracy);
  std::size_t matched = 0, i = 0;
  for (auto& p : out.points) {  // often at another rate
    while (i + 1 < records.size() && std::abs(records[i + 1][0] - p.time) <= std::abs(records[i][0] - p.time)) ++i;
    const auto& r = records[i];
    if (!(std::abs(r[0] - p.time) <= 1.5)) continue;
    ++matched;
    p.sigma = {r[2], r[1], r[3]};
    p.attitudeSigma = Vector3d(r[7], r[8], r[9]) * kArcMinute;
  }
  if (matched == 0 && !found) throw std::runtime_error(accuracy + ": is not from the same time as " + path);
  if (matched > 0) out.notes.push_back("Accuracy read from " + fs::path(accuracy).filename().string() + ".");
  return out;
}

// --- RTKLIB -------------------------------------------------------------------------------------------------------

Track readRtklib(const std::string& path) {
  Track out;
  out.frame = Track::Places;
  out.clockKnown = true;
  double ahead = -1;  // of UTC, in seconds; negative: GPS time
  bool named = false;
  std::map<std::string, std::size_t> column;  // counted with the time as one
  readLines(path, [&](std::size_t, const std::string& line) {
    if (line[0] == '%') {
      if (line.find("height=WGS84/geodetic") != std::string::npos) out.notes.push_back("Heights are above sea level.");
      auto cells = words(line.substr(1));
      if (cells.empty() || (cells[0] != "GPST" && cells[0] != "UTC" && cells[0] != "JST")) return;
      ahead = cells[0] == "UTC" ? 0 : cells[0] == "JST" ? 9 * 3600 : -1;
      column.clear();
      for (std::size_t i = 0; i < cells.size(); ++i) column[cells[i]] = i;
      named = true;
      if (!column.count("latitude(deg)") || !column.count("longitude(deg)"))
        throw std::runtime_error(
            "only solutions with latitude and longitude in degrees can be read; choose that as RTKLIB's output");
      if (!column.count("height(m)")) throw std::runtime_error("there is no height(m) column");
      return;
    }
    if (!named) throw std::runtime_error("RTKLIB's line with the names of the columns is missing");
    const auto cells = words(line);
    TrackPoint p;
    double clock;  // since 1970, in the file's kind of time, which weeks and their seconds are in as well
    if (cells.at(0).find('/') != std::string::npos) {
      int y, mo, d, h, mi;
      double s;
      if (std::sscanf((cells[0] + " " + cells.at(1)).c_str(), "%d/%d/%d %d:%d", &y, &mo, &d, &h, &mi) != 5)
        throw std::runtime_error("'" + cells[0] + " " + cells[1] + "' is not a time");
      s = number(cells[1].substr(cells[1].rfind(':') + 1));
      clock = unixDays(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
    } else {
      clock = number(cells[0]) * kWeek + number(cells.at(1)) + kGpsEpoch;
    }
    p.time = ahead < 0 ? gpsToUnix(clock - kGpsEpoch) : clock - ahead;
    const auto value = [&](const char* name) -> std::optional<double> {
      const auto it = column.find(name);
      if (it == column.end() || it->second + 1 >= cells.size()) return std::nullopt;
      return number(cells[it->second + 1]);
    };
    p.position = {value("latitude(deg)").value(), value("longitude(deg)").value(), value("height(m)").value()};
    const double quality = value("Q").value_or(0);
    if (!(std::abs(quality) <= 1000)) throw std::runtime_error("a quality of " + std::to_string(quality) + " cannot be");
    p.quality = int(quality);
    p.sigma = {value("sde(m)").value_or(0), value("sdn(m)").value_or(0), value("sdu(m)").value_or(0)};
    out.points.push_back(p);
  });
  return out;
}

// --- NMEA ---------------------------------------------------------------------------------------------------------

bool goodChecksum(const std::string& line, std::size_t star) {
  unsigned sum = 0;
  for (std::size_t i = 1; i < star; ++i) sum ^= static_cast<unsigned char>(line[i]);
  unsigned wanted = 0;
  return std::sscanf(line.c_str() + star + 1, "%2x", &wanted) == 1 && wanted == sum;
}

Track readNmea(const std::string& path) {
  static constexpr int kQuality[] = {0, 5, 4, 0, 1, 2, 0, 0, 0};  // of GGA to RTKLIB's
  Track out;
  out.frame = Track::Places;
  out.clockKnown = true;
  bool checked = false;                            // whether the log has checksums, as it should
  std::optional<std::pair<double, Vector3d>> gst;  // accuracy, and its time of day, that came before its position
  std::optional<double> day;                       // Unix time at the start of the day of `lastClock`
  double lastClock = 0;                            // seconds of the day
  int midnights = 0;                               // passed since the first sentence, until the date is known
  std::size_t damaged = 0, undated = 0;
  const auto clockOf = [&](const std::string& hhmmss) {
    if (hhmmss.size() < 6) throw std::runtime_error("'" + hhmmss + "' is not a time");
    const double t = number(hhmmss.substr(0, 2)) * 3600 + number(hhmmss.substr(2, 2)) * 60 + number(hhmmss.substr(4));
    if (t < lastClock - 43200) {
      if (day) *day += 86400;
      ++midnights;
    }
    return lastClock = t;
  };
  const auto degrees = [](const std::string& value, const std::string& side) {  // ddmm.mmmm
    const double v = number(value), whole = std::floor(v / 100);
    return (whole + (v - whole * 100) / 60) * (side == "S" || side == "W" ? -1 : 1);
  };
  const auto dated = [&](double start) {
    if (!day)  // so the sentences before were on this day or an earlier one
      for (auto& p : out.points) p.time += start - midnights * 86400.0;
    undated = 0;
    day = start;
  };
  readLines(path, [&](std::size_t, const std::string& whole) {
    const auto dollar = whole.find('$');
    if (dollar == std::string::npos) return;
    const std::string line = whole.substr(dollar);
    const auto star = line.find('*');
    if (line.size() < 7 || (star == std::string::npos ? checked : !goodChecksum(line, star))) return void(++damaged);
    checked = checked || star != std::string::npos;
    const auto f = splitCells(line.substr(0, star));
    const std::string type = f[0].size() >= 6 ? f[0].substr(3) : "";
    if (type == "GGA") {
      if (f.size() < 13) return void(++damaged);  // cut off, perhaps in the middle of a number
      if (f[1].empty() || f[2].empty() || f[4].empty() || f[6].empty() || f[6] == "0") return;
      TrackPoint p;
      const double clock = clockOf(f[1]);
      p.time = clock + (day ? *day : midnights * 86400.0);
      if (!day) ++undated;
      // Heights are above sea level; with the geoid's height added, above the ellipsoid like all others here.
      p.position = {degrees(f[2], f[3]), degrees(f[4], f[5]), number(f[9]) + (f[11].empty() ? 0 : number(f[11]))};
      if (f[11].empty() && out.notes.empty())
        out.notes.push_back("Heights are above sea level: the file does not give the geoid's height.");
      const int q = int(number(f[6]));
      p.quality = q >= 0 && q <= 8 ? kQuality[q] : 0;
      if (gst && std::abs(gst->first - clock) < 1e-3) p.sigma = gst->second;
      out.points.push_back(p);
    } else if (type == "GST" && f.size() > 8) {
      if (f[1].empty() || f[6].empty() || f[7].empty() || f[8].empty()) return;
      gst = {clockOf(f[1]), Vector3d(number(f[7]), number(f[6]), number(f[8]))};
      if (!out.points.empty() && std::abs(std::fmod(out.points.back().time, 86400) - gst->first) < 1e-3)
        out.points.back().sigma = gst->second;
    } else if (type == "RMC" && f.size() > 9 && f[2] == "A" && f[9].size() == 6 && !f[1].empty()) {  // A: valid
      clockOf(f[1]);
      const int year = int(number(f[9].substr(4, 2)));
      dated(unixDays(year + (year < 80 ? 2000 : 1900), int(number(f[9].substr(2, 2))), int(number(f[9].substr(0, 2)))) * 86400);
    } else if (type == "ZDA" && f.size() > 4 && !f[1].empty() && !f[2].empty() && !f[3].empty() && !f[4].empty()) {
      clockOf(f[1]);
      dated(unixDays(int(number(f[4])), int(number(f[3])), int(number(f[2]))) * 86400);
    }
  });
  if (!day && undated > 0) throw std::runtime_error(path + ": has no date; record RMC or ZDA sentences too");
  if (damaged > 0) out.notes.push_back(std::to_string(damaged) + " damaged sentences were left out.");
  return out;
}

// --- Text with named columns --------------------------------------------------------------------------------------

struct Column {
  std::string name, unit;  // of "Sd East (m)": sdeast, m
};
Column columnOf(const std::string& text) {
  Column c;
  bool inUnit = false;
  for (const char ch : lower(text)) {
    if (ch == '(' || ch == '[')
      inUnit = true;
    else if (ch == ')' || ch == ']')
      inUnit = false;
    else if (std::isalnum(static_cast<unsigned char>(ch)))
      (inUnit ? c.unit : c.name) += ch;
  }
  for (const char* unit : {"_deg", "_rad", "_m", "_ft", "_s", "_ns"}) {
    const std::string whole = lower(text), end = unit;
    if (c.unit.empty() && whole.size() > end.size() && whole.compare(whole.size() - end.size(), end.size(), end) == 0) {
      c.unit = end.substr(1);
      c.name.resize(c.name.size() - c.unit.size());
    }
  }
  return c;
}

const std::map<std::string, std::vector<const char*>> kColumns = {
    {"time",
     {"time", "timestamp", "t", "gpstime", "utctime", "unixtime", "utc", "seconds", "sec", "sow", "tow", "gpssow", "gpsseconds",
      "gpstow", "secondsofweek", "timeofweek"}},
    {"week", {"week", "gpsweek"}},
    {"x", {"x", "e", "east", "easting", "tx", "px", "posx"}},
    {"y", {"y", "n", "north", "northing", "ty", "py", "posy"}},
    {"z",
     {"z", "u", "up", "h", "height", "alt", "altitude", "elevation", "elev", "ellipsoidalheight", "ellheight", "hell", "tz", "pz",
      "posz"}},
    {"lat", {"latitude", "lat"}},
    {"lon", {"longitude", "lon", "long", "lng"}},
    {"roll", {"roll"}},
    {"pitch", {"pitch"}},
    {"yaw", {"yaw"}},
    {"heading", {"heading", "azimuth", "hdg", "trueheading"}},
    {"qx", {"qx"}},
    {"qy", {"qy"}},
    {"qz", {"qz"}},
    {"qw", {"qw"}},
    {"sdx", {"sdx", "sde", "sdeast", "sdeasting", "stdeast", "sigmaeast", "easterror", "rmseast", "sigmax"}},
    {"sdy", {"sdy", "sdn", "sdnorth", "sdnorthing", "stdnorth", "sigmanorth", "northerror", "rmsnorth", "sigmay"}},
    {"sdz", {"sdz", "sdu", "sdup", "sdheight", "stdup", "sigmaup", "uperror", "rmsup", "rmsdown", "sigmaz", "sddown"}},
    {"sdroll", {"sdroll", "rollsd", "stdroll"}},
    {"sdpitch", {"sdpitch", "pitchsd", "stdpitch"}},
    {"sdyaw", {"sdyaw", "sdheading", "headingsd", "stdheading", "stdyaw"}},
    {"quality", {"q", "quality", "fixtype"}}};

std::vector<std::string> cellsOf(const std::string& line, char separator) {
  if (separator == ' ') return words(line);
  std::string text = line;
  if (separator != ',') {
    std::replace(text.begin(), text.end(), ',', '.');  // as German and French spreadsheets write numbers
    std::replace(text.begin(), text.end(), separator, ',');
  }
  auto cells = splitCells(text);
  for (auto& c : cells)
    if (c.size() >= 2 && c.front() == '"' && c.back() == '"') c = c.substr(1, c.size() - 2);
  return cells;
}

bool isFoot(const std::string& unit) {
  for (const char* foot : {"ft", "feet", "usft", "ftus", "ussurveyfeet"})
    if (unit == foot) return true;
  return false;
}

// Some files, such as our own, give each position twice: as latitude and longitude, and as eastings and northings. Then the
// yaw is from grid east and the height is in the grid's unit. Both follow from comparing the two.
void fromBoth(Track& t, const std::vector<Eigen::Vector2d>& grid, bool yaw, bool unitKnown) {
  std::size_t far = 0;
  for (std::size_t i = 0; i < grid.size(); ++i)
    if ((grid[i] - grid[0]).norm() > (grid[far] - grid[0]).norm()) far = i;
  const Vector3d a = t.points[0].position, b = t.points[far].position;
  const double lat = (a.x() + b.x()) / 2 * kDegree, s = std::sin(lat), w = std::sqrt(1 - 6.69437999014e-3 * s * s);
  const Eigen::Vector2d ground(std::remainder(b.y() - a.y(), 360) * kDegree * 6378137.0 / w * std::cos(lat),
                               (b.x() - a.x()) * kDegree * 6378137.0 * (1 - 6.69437999014e-3) / (w * w * w));
  const Eigen::Vector2d map = grid[far] - grid[0];
  if (ground.norm() < 5) return;  // too short to tell, and then it matters little
  if (yaw) {
    const double turn = std::atan2(map.y(), map.x()) - std::atan2(ground.y(), ground.x());
    for (auto& p : t.points) p.rollPitchYaw.z() = std::remainder(p.rollPitchYaw.z() - turn, 2 * M_PI);
  }
  if (!unitKnown && std::abs(ground.norm() / map.norm() / kUsSurveyFoot - 1) < 0.01) {
    for (auto& p : t.points) p.position.z() *= kUsSurveyFoot, p.sigma *= kUsSurveyFoot;
    t.notes.push_back("Heights were taken to be in feet, like the eastings and northings.");
  }
}

Clock guessClock(double first, const std::string& name) {
  if (first < 0 || first > kWeek + 86400) return Clock::Unix;
  return name.rfind("utc", 0) == 0 ? Clock::UtcWeek : Clock::GpsWeek;
}

// Whether the track in a grid starts at this latitude and longitude. Roughly: not every file means the same datum.
bool isAt(const std::vector<Vector3d>& place, const Track& t) {
  try {
    return (toGrid(place, t.epsg)[0] - t.points[0].position).head<2>().norm() < 10;
  } catch (const std::exception&) {  // not even in the area of the system
    return false;
  }
}

// Turns headings from true north into yaws from grid east, for positions in a grid.
void yawInGrid(Track& t) {
  std::vector<Vector3d> positions;
  for (const auto& p : t.points) positions.push_back(p.position);
  Track there = t;
  there.frame = Track::Places, there.epsg = 0;
  positions = fromGrid(positions, t.epsg);
  for (std::size_t i = 0; i < positions.size(); ++i) there.points[i].position = positions[i];
  there = inGrid(there, t.epsg);
  for (std::size_t i = 0; i < positions.size(); ++i) t.points[i].rollPitchYaw.z() = there.points[i].rollPitchYaw.z();
}

Track readText(const std::string& path, const TrackFileOptions& options) {
  Track out;
  char separator = 0;
  std::map<std::string, std::pair<std::size_t, std::string>> column;  // with the unit
  bool tum = false;
  double unit = 1, widest = 0;
  std::size_t named = 0;  // columns
  std::string timeName;
  std::vector<Eigen::Vector2d> grid;  // in the file's unit, if the track is of latitudes and longitudes
  std::vector<Vector3d> places;       // the other way round: the first
  const auto has = [&](const char* name) { return column.count(name) == 1; };
  const auto begin = [&](const std::string& line) {
    std::string header = line;
    header.erase(0, std::min(header.find_first_not_of("#%/ \t"), header.size()));
    separator = header.find('\t') != std::string::npos  ? '\t'
                : header.find(';') != std::string::npos ? ';'
                : header.find(',') != std::string::npos ? ','
                                                        : ' ';
    const auto cells = cellsOf(header, separator);
    if (std::all_of(cells.begin(), cells.end(), [](const auto& c) { return numberIn(c).has_value(); })) {
      if (cells.size() != 8 || separator != ' ')
        throw std::runtime_error("the first line should name the columns, such as time,x,y,z or time,latitude,longitude,height");
      return tum = true;
    }
    for (std::size_t i = 0; i < cells.size(); ++i) {
      const Column c = columnOf(cells[i]);
      for (const auto& [name, words] : kColumns)
        if (std::find(words.begin(), words.end(), c.name) != words.end() && column.emplace(name, std::pair(i, c.unit)).second &&
            name == "time")
          timeName = c.name;
    }
    named = cells.size();
    const bool grid = has("x") && has("y"), places = has("lat") && has("lon");
    if (line[0] == '#' && !(has("time") && (grid || places))) return column.clear(), false;  // a remark
    if (has("qx") && has("qw") && separator == ' ' && line[0] == '#') return tum = true, false;
    if (!has("time")) throw std::runtime_error("there is no column named time");
    out.frame = places && !(grid && options.epsg != 0) ? Track::Places : options.epsg != 0 ? Track::Grid : Track::Local;
    if (!grid && !places)
      throw std::runtime_error("there are no columns named x and y, east and north, or latitude and longitude");
    if (!has("z")) throw std::runtime_error("there is no column named z or height");
    out.attitude = has("roll") && has("pitch") && (has("yaw") || has("heading"));
    // The system says nothing about the heights that come with latitudes: --epsg may be the one that is wanted.
    unit = unitOf(options.units, out.frame == Track::Places ? 0 : options.epsg).metres;
    return false;
  };
  if (options.epsg != 0) crsName(options.epsg);  // throws if it is not one
  // In metres or as the column says, or else in `unit`.
  const auto unitIn = [&](const char* name) {
    const auto it = column.find(name);
    const std::string said = it == column.end() ? "" : it->second.second;
    return said == "m" || said == "metres" || said == "meters" ? 1 : isFoot(said) ? kUsSurveyFoot : unit;
  };
  bool started = false;
  readLines(path, [&](std::size_t, const std::string& line) {
    if (!started || (line[0] == '#' && out.points.empty())) {
      const bool data = begin(line);
      started = tum || !column.empty();
      if (!data) return;
    }
    if (line[0] == '#' || line[0] == '%') return;
    TrackPoint p;
    if (tum) {
      const auto cells = words(line);
      if (cells.size() != 8) throw std::runtime_error("expected 8 numbers: time x y z qx qy qz qw");
      p.time = number(cells[0]);
      p.position = Vector3d(number(cells[1]), number(cells[2]), number(cells[3])) *
                   unitOf(options.units, 0).metres;  // the format is in metres
      const Eigen::Quaterniond q(number(cells[7]), number(cells[4]), number(cells[5]), number(cells[6]));
      if (!(std::abs(q.norm() - 1) < 0.01)) throw std::runtime_error("the last four numbers are not a rotation");
      p.rollPitchYaw = rollPitchYawOf(q.normalized().toRotationMatrix());
      out.points.push_back(p);
      return;
    }
    const auto cells = cellsOf(line, separator);
    for (std::size_t i = named; i < cells.size() && separator != ' '; ++i)
      if (!cells[i].empty())
        throw std::runtime_error("there are more cells than column names; numbers need a point, not a comma, between commas");
    const auto value = [&](const char* name) {
      const std::size_t i = column.at(name).first;
      if (i >= cells.size()) throw std::runtime_error("there are fewer cells than column names");
      return number(cells[i]);
    };
    const auto maybe = [&](const char* name) {
      return has(name) && column[name].first < cells.size() ? numberIn(cells[column[name].first]).value_or(0) : 0;
    };
    p.time = value("time") * (column["time"].second == "ns" ? 1e-9 : 1);
    if (has("week")) p.time = gpsToUnix(value("week") * kWeek + p.time);
    const double z = value("z") * unitIn("z");
    if (out.frame == Track::Places) {
      const double scale = column["lat"].second == "rad" ? 1 / kDegree : 1;
      p.position = {value("lat") * scale, value("lon") * scale, z};
      if (!(std::abs(p.position.x()) <= 90 && std::abs(p.position.y()) <= 360))
        throw std::runtime_error("the latitude or longitude is out of range");
      if (has("x") && has("y")) grid.push_back({value("x"), value("y")});
    } else {
      const double scale = unitIn("x");
      p.position = {value("x") * scale, value("y") * scale, z};
      if (out.points.empty() && has("lat") && has("lon")) {
        const double degrees = column["lat"].second == "rad" ? 1 / kDegree : 1;
        places.push_back({value("lat") * degrees, value("lon") * degrees, z});
      }
    }
    if (out.attitude) {
      p.rollPitchYaw = {value("roll"), value("pitch"), value(has("yaw") ? "yaw" : "heading")};
      widest = std::max(widest, p.rollPitchYaw.cwiseAbs().maxCoeff());
    }
    p.sigma = Vector3d(maybe("sdx"), maybe("sdy"), maybe("sdz")) * unitIn("sdx");
    p.attitudeSigma = {maybe("sdroll"), maybe("sdpitch"), maybe("sdyaw")};
    p.quality = int(maybe("quality"));
    out.points.push_back(p);
  });
  if (out.points.empty()) throw std::runtime_error(path + ": holds no positions");
  if (tum) {
    out.attitude = true;
    out.frame = options.epsg != 0 ? Track::Grid : Track::Local;
    if (options.units == Units::System && unitOf(Units::System, options.epsg).metres != 1)
      out.notes.push_back("Coordinates were taken to be in metres, as usual in TUM files.");
  }
  if (out.frame == Track::Grid) out.epsg = options.epsg;
  if (!places.empty() && !isAt(places, out)) {
    TrackFileOptions byPlace = options;
    byPlace.epsg = 0;
    out = readText(path, byPlace);
    out.notes.push_back("The eastings and northings are not in EPSG:" + std::to_string(options.epsg) +
                        ", so the latitudes and longitudes were used.");
    return out;
  }
  if (out.attitude && !tum) {
    const std::string& said = column["roll"].second;
    const bool degrees = said == "deg" || said == "degrees" || (said != "rad" && widest > 2 * M_PI);
    if (said.empty())
      out.notes.push_back(std::string("Roll, pitch and heading were taken to be in ") + (degrees ? "degrees." : "radians."));
    // A heading counts clockwise from north, and comes with pitch counted upwards, as in aircraft and SBET.
    const bool aircraft = !has("yaw");
    for (auto& p : out.points) {
      if (degrees) p.rollPitchYaw *= kDegree, p.attitudeSigma *= kDegree;
      if (aircraft) p.rollPitchYaw.y() *= -1, p.rollPitchYaw.z() = heading(p.rollPitchYaw.z());
    }
    if (aircraft) out.notes.push_back("Heading was taken to count clockwise from true north, and pitch upwards.");
    if (aircraft && out.frame == Track::Grid) yawInGrid(out);
  }
  if (!grid.empty())
    fromBoth(out, grid, out.attitude && has("yaw"), options.units != Units::System || !column["z"].second.empty());
  out.clockKnown = has("week");
  if (!out.clockKnown) out.clock = guessClock(out.points.front().time, timeName);
  if (!out.clockKnown && !options.clock && out.clock == Clock::Unix && timeName.rfind("gps", 0) == 0)
    out.notes.push_back("Times were taken to be Unix time. If they count GPS seconds since 1980, choose that clock.");
  return out;
}

// --- Which is it --------------------------------------------------------------------------------------------------

Track readAny(const std::string& path, const TrackFileOptions& options) {
  if (fs::is_directory(path)) return trackOf(openPath(path), {Sampling::EveryScan, 0});
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error(path + ": could not be read");
  std::string start(4096, '\0');
  in.read(start.data(), std::streamsize(start.size()));
  start.resize(std::size_t(in.gcount()));
  in.close();
  if (start.empty()) throw std::runtime_error(path + ": is empty");
  const std::string ext = extensionOf(path);
  if (start.find('\0') != std::string::npos || ext == ".sbet") {
    if (looksLikeSbet(path)) return readSbet(path, options.accuracy);
    throw std::runtime_error(path + ": is not text, and not an SBET trajectory either");
  }
  if (start.find("GGA,") != std::string::npos && start.find('$') != std::string::npos) return readNmea(path);
  if (ext == ".pos" || start.rfind("% program", 0) == 0 || start.find("latitude(deg)") < start.find('\n', start.find("\n%"))) {
    if (start[0] == '%') return readRtklib(path);
  }
  return readText(path, options);
}

// --- Writing ------------------------------------------------------------------------------------------------------

template <std::size_t N>
void put(std::ostream& out, const std::array<double, N>& record) {
  out.write(reinterpret_cast<const char*>(record.data()), sizeof record);
}

double weekSecondsOf(const Track& t, double time) {
  if (t.clock == Clock::GpsWeek) return time;
  Track one;
  one.clock = t.clock, one.points.resize(1);
  one.points[0].time = time;
  useUnixTime(one, 1.7e9);  // the week does not matter
  return gpsWeekSeconds(one.points[0].time);
}

void writeSbet(const Track& in, const std::string& path, std::vector<std::string>& written) {
  const Track t = asPlaces(in);
  const auto& p = t.points;
  const bool sigmas = std::all_of(p.begin(), p.end(), [](const auto& q) { return (q.sigma.array() > 0).all(); });
  if (const std::string old = accuracyBeside(path); !sigmas && !old.empty())
    throw std::runtime_error(
        old + ": would be taken for the accuracy of the new file, which has none. Delete it, or choose another name");
  std::vector<double> times;
  for (const auto& q : p) times.push_back(weekSecondsOf(t, q.time));
  // Readers expect the time to increase, so it runs on past the end of the week.
  for (std::size_t i = 1; i < times.size(); ++i)
    while (times[i] < times[i - 1] - kWeek / 2) times[i] += kWeek;
  writeFile(path, [&](std::ostream& out) {
    for (std::size_t i = 0; i < p.size(); ++i) {
      const std::size_t a = i > 0 ? i - 1 : i, b = i + 1 < p.size() ? i + 1 : i;
      const double lat = p[i].position.x() * kDegree, s = std::sin(lat), w = std::sqrt(1 - 6.69437999014e-3 * s * s);
      const double span = p[b].time - p[a].time;
      const Vector3d step = p[b].position - p[a].position;
      const double north = step.x() * kDegree * 6378137.0 * (1 - 6.69437999014e-3) / (w * w * w);
      const double east = std::remainder(step.y(), 360) * kDegree * 6378137.0 / w * std::cos(lat);
      const Vector3d v = span > 0 ? Vector3d(Vector3d(north, -east, step.z()) / span) : Vector3d(Vector3d::Zero());
      const auto& r = p[i].rollPitchYaw;
      // Velocities along north, west and up, as in Applanix's own files when the wander angle is 0. Accelerations and turn
      // rates are left at 0: they are the IMU's business, and positions this far apart do not tell them.
      put(out, std::array<double, kSbet>{times[i], lat, p[i].position.y() * kDegree, p[i].position.z(), v.x(), v.y(), v.z(),
                                         t.attitude ? r.x() : 0, t.attitude ? -r.y() : 0, t.attitude ? heading(r.z()) : 0, 0, 0,
                                         0, 0, 0, 0, 0});
    }
  });
  written.push_back(path);
  if (!sigmas) return;
  const std::string beside = fs::path(path).replace_extension(".smrmsg").string();
  writeFile(beside, [&](std::ostream& out) {
    for (std::size_t i = 0; i < p.size(); ++i) {
      const Vector3d &s = p[i].sigma, a = p[i].attitudeSigma / kArcMinute;
      put(out, std::array<double, kSmrmsg>{times[i], s.y(), s.x(), s.z(), 0, 0, 0, a.x(), a.y(), a.z()});
    }
  });
  written.push_back(beside);
}

void writeCsv(const Track& t, const std::string& path, double unit) {
  std::vector<Vector3d> places;
  if (t.frame == Track::Grid) {
    for (const auto& p : t.points) places.push_back(p.position);
    places = fromGrid(places, t.epsg);
  }
  const bool sigmas = std::any_of(t.points.begin(), t.points.end(), [](const auto& p) { return (p.sigma.array() > 0).any(); });
  const bool turns =
      std::any_of(t.points.begin(), t.points.end(), [](const auto& p) { return (p.attitudeSigma.array() > 0).any(); });
  const bool grades = std::any_of(t.points.begin(), t.points.end(), [](const auto& p) { return p.quality != 0; });
  writeFile(path, [&](std::ostream& out) {
    out << (t.frame == Track::Places ? "time,latitude,longitude,height" : "time,x,y,z") << (t.attitude ? ",roll,pitch,yaw" : "")
        << (places.empty() ? "" : ",latitude,longitude") << (sigmas ? ",sd_x,sd_y,sd_z" : "")
        << (turns ? ",sd_roll,sd_pitch,sd_yaw" : "") << (grades ? ",quality" : "") << "\n";
    for (std::size_t i = 0; i < t.points.size(); ++i) {
      const auto& p = t.points[i];
      const Vector3d &a = p.rollPitchYaw, s = p.sigma / unit, &r = p.attitudeSigma;
      if (t.frame == Track::Places) {
        out << format("%.6f,%.9f,%.9f,%.4f", p.time, p.position.x(), p.position.y(), p.position.z() / unit);
      } else {
        const Vector3d q = p.position / unit;
        out << format("%.6f,%.4f,%.4f,%.4f", p.time, q.x(), q.y(), q.z());
      }
      if (t.attitude) out << format(",%.6f,%.6f,%.6f", a.x(), a.y(), a.z());
      if (!places.empty()) out << format(",%.9f,%.9f", places[i].x(), places[i].y());
      if (sigmas) out << format(",%.4f,%.4f,%.4f", s.x(), s.y(), s.z());
      if (turns) out << format(",%.6f,%.6f,%.6f", r.x(), r.y(), r.z());
      if (grades) out << format(",%d", p.quality);
      out << "\n";
    }
  });
}

void writeTum(const Track& t, const std::string& path) {
  writeFile(path, [&](std::ostream& out) {
    out << "# timestamp tx ty tz qx qy qz qw\n";
    for (const auto& p : t.points) {
      TrajectoryPoint at{p.time, p.position, p.rollPitchYaw};
      const Eigen::Quaterniond q(at.transform().linear());
      out << format("%.6f %.4f %.4f %.4f %.9f %.9f %.9f %.9f\n", p.time, p.position.x(), p.position.y(), p.position.z(), q.x(),
                    q.y(), q.z(), q.w());
    }
  });
}

// The oldest version of DXF, which every CAD program reads: a 3D polyline.
void writeDxf(const Track& t, const std::string& path, double unit, bool closed) {
  writeFile(path, [&](std::ostream& out) {
    out << "0\nSECTION\n2\nENTITIES\n0\nPOLYLINE\n8\nTRAJECTORY\n66\n1\n70\n"
        << (closed ? 9 : 8)  // 8: 3D, 1: closed
        << "\n10\n0.0\n20\n0.0\n30\n0.0\n";
    for (const auto& p : t.points) {
      const Vector3d q = p.position / unit;
      out << format("0\nVERTEX\n8\nTRAJECTORY\n70\n32\n10\n%.4f\n20\n%.4f\n30\n%.4f\n", q.x(), q.y(), q.z());
    }
    out << "0\nSEQEND\n8\nTRAJECTORY\n0\nENDSEC\n0\nEOF\n";
  });
}

void writeKml(const Track& in, const std::string& path, bool closed) {
  Track t = asPlaces(in);
  if (closed) t.points.push_back(t.points.front());
  writeFile(path, [&](std::ostream& out) {
    // On the ground: Google Earth counts heights from sea level, and these are above the ellipsoid.
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document><name>Trajectory</name>\n"
           "<Style id=\"path\"><LineStyle><color>ff00a5ff</color><width>3</width></LineStyle></Style>\n"
           "<Placemark><name>Trajectory</name><styleUrl>#path</styleUrl><LineString><tessellate>1</tessellate>"
           "<altitudeMode>clampToGround</altitudeMode><coordinates>\n";
    for (const auto& p : t.points) out << format("%.9f,%.9f,%.3f\n", p.position.y(), p.position.x(), p.position.z());
    out << "</coordinates></LineString></Placemark></Document></kml>\n";
  });
}

void writeGeoJson(const Track& in, const std::string& path, bool closed) {
  const Track t = asPlaces(in);
  writeFile(path, [&](std::ostream& out) {
    out << "{\"type\":\"FeatureCollection\",\"features\":[{\"type\":\"Feature\",\"properties\":{\"name\":\"Trajectory\""
        << format(",\"start\":%.3f,\"end\":%.3f", t.points.front().time, t.points.back().time)
        << "},\"geometry\":{\"type\":\"LineString\",\"coordinates\":[\n";
    for (std::size_t i = 0; i < t.points.size(); ++i) {
      const auto& p = t.points[i].position;
      out << (i ? ",\n" : "") << format("[%.9f,%.9f,%.3f]", p.y(), p.x(), p.z());
    }
    if (const auto& p = t.points.front().position; closed) out << format(",\n[%.9f,%.9f,%.3f]", p.y(), p.x(), p.z());
    out << "]}}]}\n";
  });
}

}  // namespace

Track readTrack(const std::string& path, const TrackFileOptions& options) {
  Track out = readAny(path, options);
  if (out.points.empty()) throw std::runtime_error(path + ": holds no positions");
  if (options.clock && !out.clockKnown)
    out.clock = *options.clock;
  else if (options.clock && *options.clock != out.clock)
    out.notes.push_back("The file itself says what its times count, so the clock that was given was not used.");
  for (const auto& p : out.points)
    if (!p.position.allFinite() || !std::isfinite(p.time) || !p.rollPitchYaw.allFinite())
      throw std::runtime_error(path + ": holds something that is not a number");
  return out;
}

const std::vector<TrackFormat>& trackFormats() {
  static const std::vector<TrackFormat> all = {{".csv", "Table", false},
                                               {".sbet", "SBET, for lidar and survey software", true},
                                               {".tum", "TUM, for comparing SLAM results", false},
                                               {".dxf", "DXF 3D polyline, for CAD", false},
                                               {".kml", "KML, for Google Earth", true},
                                               {".geojson", "GeoJSON, for GIS", true}};
  return all;
}

bool drawsLine(const std::string& path) {
  const std::string ext = extensionOf(path);
  return ext == ".dxf" || ext == ".kml" || ext == ".geojson";
}

std::vector<std::string> writeTrack(const Track& track, const std::string& path, Units units, bool closed) {
  if (track.points.empty()) throw std::runtime_error("there are no positions to export");
  if (closed && !drawsLine(path)) throw std::runtime_error("only .dxf, .kml and .geojson files can have a closed outline");
  const double unit = unitOf(units, track.epsg).metres;
  const std::string ext = extensionOf(path);
  std::vector<std::string> written;
  if (ext == ".sbet") return writeSbet(track, path, written), written;
  if (ext == ".csv")
    writeCsv(track, path, unit);
  else if (ext == ".tum" || ext == ".dxf") {
    if (track.frame == Track::Places)
      throw std::runtime_error(ext + " files need eastings and northings; choose a coordinate system");
    ext == ".tum" ? writeTum(track, path) : writeDxf(track, path, unit, closed);
  } else if (ext == ".kml")
    writeKml(track, path, closed);
  else if (ext == ".geojson")
    writeGeoJson(track, path, closed);
  else
    throw std::runtime_error(path + ": choose a name that ends in .csv, .sbet, .tum, .dxf, .kml or .geojson");
  return {path};
}

}  // namespace lio_sam_offline
