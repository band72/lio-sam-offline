#include "ros_topics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "../../src/bag_source.hpp"
#include "../../src/cdr.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "las_read.hpp"
#include "sensors.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;

namespace {

constexpr const char* kImu = "sensor_msgs/msg/Imu";
constexpr const char* kGnss = "sensor_msgs/msg/NavSatFix";
constexpr double kSlowestImu = 200;        // Hz; slower IMU readings leave too few between scans
constexpr std::size_t kReadings = 50;      // of each IMU topic, to judge it by
constexpr std::size_t kMostRead = 200000;  // messages looked at for the first scans and readings

std::string format(const char* pattern, double value) {
  char text[64];
  std::snprintf(text, sizeof text, pattern, value);
  return text;
}
// Whole hertz from 9.5 Hz up, as a rate of about 100 Hz is meant; tenths below; rarer than that, not worth a number.
std::string rateText(double hz) {
  if (hz < 0.05) return "under 0.1 Hz";
  return hz >= 9.5 ? format("%.0f Hz", hz) : format("%.1f Hz", hz);
}
// A little under is as meant: readings are timed by the IMU's own clock, and a driver may drop one now and then.
bool fastEnough(double hz) { return hz >= kSlowestImu * 0.98; }

struct Topic {
  std::string type;
  std::size_t count = 0;  // 0: the file does not say
  double hz = 0;          // 0: not known
};

// The first scan of a lidar topic, as its message describes it and as the program reads it.
struct FirstScan {
  std::uint32_t rows = 0, columns = 0;
  std::vector<std::string> fields;
  bool read = false;  // the program could read it
  std::string problem;
  int lowestRing = 0, highestRing = 0;
  double spans = 0;  // s, from the first point to the last
  std::optional<LidarScan> scan;
};

struct FirstReadings {
  std::size_t seen = 0;
  std::vector<std::int64_t> stamps;  // of the readings, by the IMU's clock
  bool orientation = false;          // any reading has one
  double magnitude = 0;              // mean length of the acceleration
  std::string problem;
};

FirstScan firstScan(const BagMessage& m) {
  FirstScan s;
  // Rows, columns and fields are a PointCloud2's; other types, such as Livox's own, have none of them.
  if (m.topic->type == "sensor_msgs/msg/PointCloud2") try {
      Cdr in(m.data, m.size, m.encoding);
      in.headerStamp();
      const auto rows = in.get<std::uint32_t>(), columns = in.get<std::uint32_t>();
      std::vector<std::string> fields;
      const auto n = in.get<std::uint32_t>();
      for (std::uint32_t i = 0; i < n && i < 1000; ++i) {
        fields.push_back(in.string());
        in.get<std::uint32_t>();
        in.get<std::uint8_t>();
        in.get<std::uint32_t>();
      }
      s.rows = rows, s.columns = columns, s.fields = std::move(fields);  // only all of it
    } catch (const std::exception&) {                                    // damaged: reading it below says so
    }
  try {
    LidarScan scan = decodeLidar(m.topic->type, m.data, m.size, m.encoding);
    s.read = !scan.points.empty();
    if (s.read) {
      const auto [low, high] = std::minmax_element(scan.points.begin(), scan.points.end(),
                                                   [](const LidarPoint& a, const LidarPoint& b) { return a.ring < b.ring; });
      s.lowestRing = low->ring;
      s.highestRing = high->ring;
      const auto [first, last] = std::minmax_element(scan.points.begin(), scan.points.end(),
                                                     [](const LidarPoint& a, const LidarPoint& b) { return a.time < b.time; });
      s.spans = double(last->time) - double(first->time);
    }
    s.scan = std::move(scan);
  } catch (const std::exception& e) {
    s.problem = e.what();
  }
  return s;
}

struct Recording {
  std::vector<std::string> files;
  double seconds = 0;
  std::map<std::string, Topic> topics;
  std::map<std::string, FirstScan> scans;
  std::map<std::string, FirstReadings> imu;
  std::vector<std::string> lidar, imus, gnss;  // topic names of each kind
  std::vector<std::string> packets;            // of the scanner's raw packets, not yet point clouds
};

// Whether a reading has an orientation: not if its driver says so (REP 145), nor if it leaves the identity in place.
bool hasOrientation(const BagMessage& m) {
  Cdr in(m.data, m.size, m.encoding);
  in.headerStamp();
  const double x = in.get<double>(), y = in.get<double>(), z = in.get<double>(), w = in.get<double>();
  const double covariance = in.get<double>();
  if (covariance == -1) return false;
  if (x == 0 && y == 0 && z == 0 && (w == 1 || w == 0)) return false;
  return std::sqrt(x * x + y * y + z * z + w * w) > 0.5;
}

Recording readRecording(const std::string& path) {
  Recording r;
  std::vector<std::unique_ptr<BagSource>> sources;
  for (const auto& f : recordingFiles(path)) {
    sources.push_back(openBagFile(f));
    r.files.push_back(fs::path(f).filename().string());
  }
  std::int64_t start = 0, end = 0;
  for (const auto& s : sources) {
    if (s->start == 0 && s->end == 0) continue;
    if (start == 0 || s->start < start) start = s->start;
    end = std::max(end, s->end);
    for (const auto& t : s->topics) {
      Topic& topic = r.topics[t.name];
      topic.type = t.type;
      topic.count += t.count;
    }
  }
  for (const auto& s : sources)  // topics of empty files too
    for (const auto& t : s->topics) r.topics.emplace(t.name, Topic{t.type, 0, 0});
  r.seconds = double(end - start) * 1e-9;
  for (auto& [name, t] : r.topics) {
    if (r.seconds > 0 && t.count > 1) t.hz = double(t.count) / r.seconds;
    if (isLidarType(t.type)) r.lidar.push_back(name);
    if (t.type == kImu) r.imus.push_back(name);
    if (t.type == kGnss) r.gnss.push_back(name);
    if (t.type.find("Packet") != std::string::npos || t.type == "velodyne_msgs/msg/VelodyneScan") r.packets.push_back(name);
  }

  // The first scan of each lidar topic and the first readings of each IMU topic, from the start of the recording.
  std::set<std::string> wanted(r.lidar.begin(), r.lidar.end());
  wanted.insert(r.imus.begin(), r.imus.end());
  std::map<std::string, double> sums;
  for (auto& s : sources) {
    if (wanted.empty()) break;
    s->select(wanted);
    BagMessage m;
    std::size_t read = 0;
    try {
      while (!wanted.empty() && read++ < kMostRead && s->next(m)) {
        const std::string& name = m.topic->name;
        if (!wanted.count(name)) continue;
        if (m.topic->type != kImu) {
          r.scans[name] = firstScan(m);
          wanted.erase(name);
          continue;
        }
        FirstReadings& f = r.imu[name];
        try {
          const ImuSample sample = decodeImu(m.data, m.size, m.encoding);
          f.orientation = f.orientation || hasOrientation(m);
          f.stamps.push_back(sample.stampNs);
          sums[name] += sample.linearAcceleration.norm();
          f.magnitude = sums[name] / double(++f.seen);
        } catch (const std::exception& e) {
          f.problem = e.what();
          wanted.erase(name);
        }
        if (f.seen >= kReadings) wanted.erase(name);
      }
    } catch (const std::exception&) {  // damaged further on: what was read is enough
    }
    break;  // the first file holds the start
  }
  // An IMU's rate by its own readings: the recording's span would make one that starts a moment late look slow.
  for (auto& [name, f] : r.imu) {
    std::vector<std::int64_t> steps;
    for (std::size_t i = 1; i < f.stamps.size(); ++i)
      if (f.stamps[i] > f.stamps[i - 1]) steps.push_back(f.stamps[i] - f.stamps[i - 1]);
    if (steps.size() < 2) continue;
    std::nth_element(steps.begin(), steps.begin() + std::ptrdiff_t(steps.size() / 2), steps.end());
    r.topics[name].hz = 1e9 / double(steps[steps.size() / 2]);
  }
  return r;
}

std::string joined(const std::vector<std::string>& names, const std::string& skip = "") {
  std::string out;
  for (const auto& n : names)
    if (n != skip) out += (out.empty() ? "`" : ", `") + n + "`";
  return out;
}

std::vector<std::string> conflicts(const Recording& r, const Config& c) {
  std::vector<std::string> out;
  const auto missing = [&](const char* key, const std::string& topic, const std::vector<std::string>& there, const char* kind) {
    if (std::find(there.begin(), there.end(), topic) != there.end()) return false;
    out.push_back(std::string(key) + " `" + topic + "` is not in the file; " +
                  (there.empty() ? std::string("it has no ") + kind + " topic at all"
                                 : "it has " + joined(there) + ": set " + key + " to one of them"));
    return true;
  };
  const bool packets = std::find(r.packets.begin(), r.packets.end(), c.pointCloudTopic) != r.packets.end();
  if (packets)
    out.push_back("pointCloudTopic `" + c.pointCloudTopic +
                  "` holds the scanner's raw packets, which must be turned into point clouds first");
  else if (r.lidar.empty() && !r.packets.empty() && std::find(r.lidar.begin(), r.lidar.end(), c.pointCloudTopic) == r.lidar.end())
    out.push_back("pointCloudTopic `" + c.pointCloudTopic + "` is not in the file; it has no point clouds, only raw packets on " +
                  joined(r.packets) + ", which must be turned into point clouds first");
  else if (!missing("pointCloudTopic", c.pointCloudTopic, r.lidar, "lidar") && r.scans.count(c.pointCloudTopic)) {
    const FirstScan& s = r.scans.at(c.pointCloudTopic);
    if (s.rows > 1 && int(s.rows) != c.N_SCAN)
      out.push_back("N_SCAN is " + std::to_string(c.N_SCAN) + ", but the scans have " + std::to_string(s.rows) +
                    " rows: set N_SCAN: " + std::to_string(s.rows));
    else if (s.read && s.highestRing >= c.N_SCAN)
      out.push_back("N_SCAN is " + std::to_string(c.N_SCAN) + ", but the rings go up to " + std::to_string(s.highestRing) +
                    ": set N_SCAN: " + std::to_string(s.highestRing + 1));
    if (s.rows > 1 && int(s.columns) != c.Horizon_SCAN)
      out.push_back("Horizon_SCAN is " + std::to_string(c.Horizon_SCAN) + ", but the scans have " + std::to_string(s.columns) +
                    " columns: set Horizon_SCAN: " + std::to_string(s.columns));
    if (!s.problem.empty()) out.push_back("the scans on `" + c.pointCloudTopic + "` cannot be read: " + s.problem);
    if (s.scan) try {
        checkSensor(*s.scan, c);
      } catch (const std::exception& e) {
        out.push_back(e.what());
      }
  }
  if (r.lidar.size() > 1) out.push_back("there is more than one lidar topic: " + joined(r.lidar) + "; check pointCloudTopic");

  if (!missing("imuTopic", c.imuTopic, r.imus, "IMU")) {
    const Topic& t = r.topics.at(c.imuTopic);
    if (t.hz > 0 && !fastEnough(t.hz)) {
      std::string faster;
      for (const auto& n : r.imus)
        if (fastEnough(r.topics.at(n).hz))
          faster += (faster.empty() ? "" : ", ") + ("`" + n + "` (" + rateText(r.topics.at(n).hz) + ")");
      out.push_back(
          "`" + c.imuTopic + "` is at " + rateText(t.hz) + ", and LIO-SAM wants 200 Hz or more" +
          (faster.empty() ? "; no IMU topic in the file is that fast: record the IMU at 200 Hz or more" : "; faster: " + faster));
    }
    if (r.imu.count(c.imuTopic)) {
      const FirstReadings& f = r.imu.at(c.imuTopic);
      if (c.imuHasOrientation && f.seen > 0 && !f.orientation)
        out.push_back("imuHasOrientation is true, but `" + c.imuTopic + "` has no orientation: set imuHasOrientation: false");
      const bool inG = f.magnitude > 0.5 && f.magnitude < 2, inMeters = f.magnitude > 5 && f.magnitude < 15;
      if (f.seen > 0 && c.imuAccelerationInG && inMeters)
        out.push_back("imuAccelerationInG is true, but `" + c.imuTopic + "` reads in m/s²: set imuAccelerationInG: false");
      if (f.seen > 0 && !c.imuAccelerationInG && inG)
        out.push_back("imuAccelerationInG is false, but `" + c.imuTopic + "` reads in g: set imuAccelerationInG: true");
      if (!f.problem.empty()) out.push_back("the readings on `" + c.imuTopic + "` cannot be read: " + f.problem);
    }
  }
  if (r.imus.size() > 1 && std::find(r.imus.begin(), r.imus.end(), c.imuTopic) != r.imus.end())
    out.push_back("there is more than one IMU topic: " + joined(r.imus) + "; imuTopic chooses `" + c.imuTopic + "`");

  if (c.gpsFactors && !c.gpsFixTopic.empty()) missing("gpsFixTopic", c.gpsFixTopic, r.gnss, "GNSS");
  if (c.gpsFactors && c.gpsFixTopic.empty() && r.gnss.size() > 1)
    out.push_back("gpsFixTopic is empty, and there is more than one GNSS topic: " + joined(r.gnss) + "; name one");
  return out;
}

std::string describeRecording(const std::string& path, const Config* settings) {
  const Recording r = readRecording(path);
  std::ostringstream out;
  out << "# " << fs::path(path + "/").parent_path().filename().string() << "\n\n";
  out << "A recording: " << r.files.size() << (r.files.size() == 1 ? " file" : " files") << " (";
  for (std::size_t i = 0; i < r.files.size(); ++i) out << (i ? ", " : "") << r.files[i];
  out << "), " << format("%.1f", r.seconds) << " s.\n\n";

  out << "## Topics\n\n| Topic | Type | Messages | Rate |\n|---|---|---|---|\n";
  for (const auto& [name, t] : r.topics)
    out << "| `" << name << "` | " << t.type << " | " << (t.count ? std::to_string(t.count) : "?") << " | "
        << (t.hz > 0 ? rateText(t.hz) : "") << " |\n";

  if (!r.scans.empty()) out << "\n## First scan\n\n";
  for (const auto& [name, s] : r.scans) {
    out << "- `" << name << "`: ";
    if (s.rows || s.columns) out << s.rows << (s.rows == 1 ? " row by " : " rows by ") << s.columns << " columns";
    if (!s.fields.empty())
      out << ", fields " << [&] {
        std::string f;
        for (const auto& n : s.fields) f += (f.empty() ? "" : ", ") + n;
        return f;
      }();
    if (s.read)
      out << "; rings " << s.lowestRing << " to " << s.highestRing << ", one scan spans " << format("%.3f", s.spans) << " s";
    if (!s.problem.empty()) out << "; cannot be read: " << s.problem;
    out << "\n";
  }
  if (!r.imu.empty()) out << "\n## First IMU readings\n\n";
  for (const auto& [name, f] : r.imu) {
    out << "- `" << name << "`: ";
    if (f.seen == 0) {
      out << "cannot be read: " << f.problem << "\n";
      continue;
    }
    out << f.seen << " readings looked at; " << (f.orientation ? "has an orientation" : "has no orientation") << "; ";
    if (f.magnitude > 5 && f.magnitude < 15)
      out << "reads in m/s²";
    else if (f.magnitude > 0.5 && f.magnitude < 2)
      out << "reads in g";
    else
      out << "acceleration neither about 9.8 m/s² nor about 1 g";
    out << " (" << format("%.2f", f.magnitude) << " on average)\n";
  }
  if (settings) {
    out << "\n## Conflicts with the settings\n\n";
    const auto found = conflicts(r, *settings);
    if (found.empty()) out << "None found.\n";
    for (const auto& c : found) out << "- " << c << "\n";
  }
  return out.str();
}

// ---- Files without topics

constexpr const char* kNoTopics =
    "No topics: a finished cloud, not a recording. It is opened as a map; the import settings do not apply to it.\n";

std::string bytesOf(const std::string& path, std::size_t most) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error(path + ": cannot be read");
  std::string out(most, '\0');
  in.read(out.data(), std::streamsize(most));
  out.resize(std::size_t(in.gcount()));
  return out;
}

template <class T>
T at(const std::string& b, std::size_t offset) {
  T v{};
  if (offset + sizeof v <= b.size()) std::memcpy(&v, b.data() + offset, sizeof v);
  return v;
}

std::string textAt(const std::string& b, std::size_t offset, std::size_t size) {
  std::string t = b.substr(std::min(offset, b.size()), size);
  t = t.substr(0, t.find('\0'));
  while (!t.empty() && t.back() == ' ') t.pop_back();
  return t;
}

std::string nameOf(const std::string& path) { return fs::path(path).filename().string(); }

std::string describeLas(const std::string& path) {
  const std::string b = bytesOf(path, 375);
  if (b.size() < 227) throw std::runtime_error(path + ": the LAS header is cut short");
  const int major = at<std::uint8_t>(b, 24), minor = at<std::uint8_t>(b, 25);
  const std::uint8_t formatByte = at<std::uint8_t>(b, 104);
  std::uint64_t points = at<std::uint32_t>(b, 107);
  if (points == 0 && minor >= 4 && b.size() >= 255) points = at<std::uint64_t>(b, 247);
  const auto triple = [&](std::size_t offset, const char* pattern) {
    return format(pattern, at<double>(b, offset)) + ", " + format(pattern, at<double>(b, offset + 8)) + ", " +
           format(pattern, at<double>(b, offset + 16));
  };
  std::ostringstream out;
  out << "# " << nameOf(path) << "\n\nA LAS file, version " << major << "." << minor << ".\n\n";
  out << "| Header | Value |\n|---|---|\n";
  out << "| Points | " << points << " |\n";
  out << "| Point format | " << int(formatByte & 0x3f) << " |\n";
  out << "| Compressed (LAZ) | " << ((formatByte & 0xc0) ? "yes" : "no") << " |\n";
  out << "| Bytes per point | " << at<std::uint16_t>(b, 105) << " |\n";
  out << "| Scale | " << triple(131, "%g") << " |\n";
  out << "| Offset | " << triple(155, "%.3f") << " |\n";
  out << "| Lowest | " << format("%.3f", at<double>(b, 187)) << ", " << format("%.3f", at<double>(b, 203)) << ", "
      << format("%.3f", at<double>(b, 219)) << " |\n";
  out << "| Highest | " << format("%.3f", at<double>(b, 179)) << ", " << format("%.3f", at<double>(b, 195)) << ", "
      << format("%.3f", at<double>(b, 211)) << " |\n";
  out << "| Variable-length records | " << at<std::uint32_t>(b, 100) << " |\n";
  out << "| Made by | " << textAt(b, 58, 32) << " |\n";
  out << "| System identifier | " << textAt(b, 26, 32) << " |\n";
  out << "| Made on (day of year) | " << at<std::uint16_t>(b, 90) << " of " << at<std::uint16_t>(b, 92) << " |\n";
  try {
    const LasFrame frame = lasFrame(path);
    out << "| Coordinate system | " << (frame.system.empty() ? "not stated" : frame.system) << " |\n";
    out << "| Meters per unit | " << format("%.10g", frame.horizontal) << " across, " << format("%.10g", frame.vertical)
        << (frame.verticalStated ? " up" : " up (taken to be as across)") << " |\n";
    if (!frame.note.empty()) out << "| Note | " << frame.note << " |\n";
  } catch (const std::exception& e) {
    out << "| Coordinate system | " << e.what() << " |\n";
  }
  out << "\n" << kNoTopics;
  return out.str();
}

std::string describePly(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::string line, formatName;
  std::vector<std::string> comments;
  std::vector<std::pair<std::string, std::vector<std::string>>> elements;
  std::vector<std::string> counts;
  bool ended = false;
  for (int n = 0; n < 10000 && std::getline(in, line); ++n) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::istringstream words(line);
    std::string first;
    words >> first;
    if (first == "end_header") {
      ended = true;
      break;
    }
    if (first == "format") words >> formatName;
    if (first == "comment") comments.push_back(line.size() > 8 ? line.substr(8) : "");
    if (first == "element") {
      std::string name, count;
      words >> name >> count;
      elements.push_back({name, {}});
      counts.push_back(count);
    }
    if (first == "property" && !elements.empty()) {
      std::string word, last;
      while (words >> word) last = word;
      elements.back().second.push_back(last);
    }
  }
  if (!ended) throw std::runtime_error(path + ": the PLY header has no end_header");
  std::ostringstream out;
  out << "# " << nameOf(path) << "\n\nA PLY file, " << formatName << ".\n\n";
  for (std::size_t i = 0; i < elements.size(); ++i) {
    out << "- " << elements[i].first << ": " << counts[i];
    for (std::size_t j = 0; j < elements[i].second.size(); ++j) out << (j ? ", " : ", with ") << elements[i].second[j];
    out << "\n";
  }
  for (const auto& c : comments) out << "- comment: " << c << "\n";
  out << "\n" << kNoTopics;
  return out.str();
}

std::string describePcd(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::string line;
  std::ostringstream rows;
  bool data = false;
  for (int n = 0; n < 100 && std::getline(in, line); ++n) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;
    const auto space = line.find(' ');
    rows << "| " << line.substr(0, space) << " | " << (space == std::string::npos ? "" : line.substr(space + 1)) << " |\n";
    if (line.rfind("DATA", 0) == 0) {
      data = true;
      break;
    }
  }
  if (!data) throw std::runtime_error(path + ": the PCD header has no DATA line");
  std::ostringstream out;
  out << "# " << nameOf(path) << "\n\nA PCD file.\n\n| Header | Value |\n|---|---|\n" << rows.str() << "\n" << kNoTopics;
  return out.str();
}

// What sends to a UDP port, for the makes the program knows.
std::string portOwner(std::uint16_t port) {
  switch (port) {
    case 7502: return "Ouster lidar";
    case 7503: return "Ouster IMU";
    case 2368: return "Velodyne lidar";
    case 8308: return "Velodyne position";
    default: return "";
  }
}

std::string describePcap(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::string head(24, '\0');
  in.read(head.data(), 24);
  if (in.gcount() < 24) throw std::runtime_error(path + ": the pcap header is cut short");
  const std::uint32_t magic = at<std::uint32_t>(head, 0);
  const bool swapped = magic == 0xd4c3b2a1 || magic == 0x4d3cb2a1, nano = magic == 0xa1b23c4d || magic == 0x4d3cb2a1;
  if (!swapped && magic != 0xa1b2c3d4 && magic != 0xa1b23c4d) throw std::runtime_error(path + ": not a pcap file");
  const auto word = [&](const std::string& b, std::size_t offset) {
    std::uint32_t v = at<std::uint32_t>(b, offset);
    return swapped ? __builtin_bswap32(v) : v;
  };
  const std::uint32_t link = word(head, 20);
  std::size_t packets = 0, others = 0;
  double first = -1, last = 0;
  std::map<std::uint16_t, std::size_t> ports;
  std::string record(16, '\0'), packet;
  while (in.read(record.data(), 16) && in.gcount() == 16) {
    const std::uint32_t size = word(record, 8);
    if (size > (1u << 28)) break;  // damaged
    const double t = double(word(record, 0)) + double(word(record, 4)) * (nano ? 1e-9 : 1e-6);
    if (first < 0) first = t;
    last = std::max(last, t);
    packet.assign(std::min<std::uint32_t>(size, 128), '\0');
    in.read(packet.data(), std::streamsize(packet.size()));
    if (std::size_t(in.gcount()) < packet.size()) break;  // cut short
    in.seekg(std::streamoff(size) - std::streamoff(packet.size()), std::ios::cur);
    ++packets;
    // Where the IP header starts, and which IP, by the link type.
    std::size_t ip = 0;
    std::uint16_t type = 0;
    const auto big16 = [&](std::size_t o) {
      return std::uint16_t(at<std::uint8_t>(packet, o) << 8 | at<std::uint8_t>(packet, o + 1));
    };
    if (link == 1) {  // Ethernet
      ip = 14, type = big16(12);
      if (type == 0x8100) ip = 18, type = big16(16);  // VLAN
    } else if (link == 113) {                         // Linux cooked
      ip = 16, type = big16(14);
    } else if (link == 276) {  // Linux cooked v2
      ip = 20, type = big16(0);
    } else if (link == 101) {  // raw IP
      type = (at<std::uint8_t>(packet, 0) >> 4) == 6 ? 0x86dd : 0x0800;
    }
    std::size_t udp = 0;
    if (type == 0x0800 && at<std::uint8_t>(packet, ip + 9) == 17) udp = ip + std::size_t(at<std::uint8_t>(packet, ip) & 0x0f) * 4;
    if (type == 0x86dd && at<std::uint8_t>(packet, ip + 6) == 17) udp = ip + 40;
    if (udp && udp + 4 <= packet.size())
      ++ports[big16(udp + 2)];
    else
      ++others;
  }
  std::ostringstream out;
  out << "# " << nameOf(path) << "\n\nA pcap file: " << packets << " packets over "
      << format("%.1f", packets ? last - first : 0.0) << " s, link type " << link << ".\n\n";
  if (!ports.empty()) out << "| UDP port | Packets | Sent by |\n|---|---|---|\n";
  for (const auto& [port, n] : ports) out << "| " << port << " | " << n << " | " << portOwner(port) << " |\n";
  if (others) out << "\n" << others << " packets are not UDP, or of a link type this does not read.\n";
  out << "\nNo topics: the scanner's raw packets. The program cannot make a map from a pcap; record the scanner to a ROS "
         "bag, or turn the pcap into one, first.\n";
  return out.str();
}

std::string describePcapng(const std::string& path) {
  return "# " + nameOf(path) +
         "\n\nA pcapng file: not read here. `editcap -F pcap` turns it into a pcap, which is.\n\nNo topics: the scanner's raw "
         "packets. The program cannot make a map from them.\n";
}

}  // namespace

std::string describeDataFile(const std::string& path, const Config* settings) {
  if (!fs::exists(path)) throw std::runtime_error(path + ": file not found");
  if (fs::is_directory(path)) return describeRecording(path, settings);
  std::string ending = fs::path(path).extension().string();
  std::transform(ending.begin(), ending.end(), ending.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  const std::string head = bytesOf(path, 16);
  const std::uint32_t magic = at<std::uint32_t>(head, 0);
  if (head.rfind("LASF", 0) == 0) return describeLas(path);
  if (head.rfind("ply", 0) == 0) return describePly(path);
  if (head.rfind("# .PCD", 0) == 0 || head.rfind("VERSION", 0) == 0) return describePcd(path);
  if (magic == 0x0a0d0d0a) return describePcapng(path);
  if (ending == ".pcap" || magic == 0xa1b2c3d4 || magic == 0xd4c3b2a1 || magic == 0xa1b23c4d || magic == 0x4d3cb2a1)
    return describePcap(path);
  for (const char* recording : {".bag", ".mcap", ".db3", ".zstd", ".active", ".yaml"})
    if (ending == recording) return describeRecording(path, settings);
  throw std::runtime_error(path + ": not a file this reads; it reads .bag, .mcap, .db3, .las, .laz, .ply, .pcd and .pcap");
}

std::string writeRosTopics(const std::string& path, const Config* settings, const std::string& folder) {
  return writeRosTopicsText(describeDataFile(path, settings), folder);
}

std::string writeRosTopicsText(const std::string& text, const std::string& folder) {
  std::error_code ignored;
  fs::create_directories(folder, ignored);
  const fs::path file = fs::path(folder) / "ROSTOPICS.md", partial = fs::path(folder) / "ROSTOPICS.md.part";
  {
    std::ofstream out(partial, std::ios::binary);
    out << text;
    if (!out) throw std::runtime_error(partial.string() + ": cannot be written");
  }
  fs::rename(partial, file);
  return file.string();
}

}  // namespace lio_sam_offline
