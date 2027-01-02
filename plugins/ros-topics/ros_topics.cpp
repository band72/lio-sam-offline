#include "ros_topics.hpp"

#include <algorithm>
#include <cmath>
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
#include "sensors.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;

namespace {

constexpr const char* kImu = "sensor_msgs/msg/Imu";
constexpr const char* kGnss = "sensor_msgs/msg/NavSatFix";
constexpr double kSlowestImu = 100;        // Hz; LIO-SAM wants this or more
constexpr std::size_t kReadings = 50;      // of each IMU topic, to judge it by
constexpr std::size_t kMostRead = 200000;  // messages looked at for the first scans and readings

std::string format(const char* pattern, double value) {
  char text[64];
  std::snprintf(text, sizeof text, pattern, value);
  return text;
}
std::string rateText(double hz) { return hz >= 10 ? format("%.0f Hz", hz) : format("%.1f Hz", hz); }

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
  bool orientation = false;  // any reading has one
  double magnitude = 0;      // mean length of the acceleration
  std::string problem;
};

FirstScan firstScan(const BagMessage& m) {
  FirstScan s;
  try {
    Cdr in(m.data, m.size, m.encoding);
    in.headerStamp();
    s.rows = in.get<std::uint32_t>();
    s.columns = in.get<std::uint32_t>();
    const auto n = in.get<std::uint32_t>();
    for (std::uint32_t i = 0; i < n && i < 1000; ++i) {
      s.fields.push_back(in.string());
      in.get<std::uint32_t>();
      in.get<std::uint8_t>();
      in.get<std::uint32_t>();
    }
  } catch (const std::exception&) {  // not a PointCloud2: its own type says what it is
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
};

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
          f.orientation = f.orientation || sample.orientation.coeffs().norm() > 0.5;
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
  if (!missing("pointCloudTopic", c.pointCloudTopic, r.lidar, "lidar") && r.scans.count(c.pointCloudTopic)) {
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
    if (t.hz > 0 && t.hz < kSlowestImu) {
      std::string faster;
      for (const auto& n : r.imus)
        if (r.topics.at(n).hz >= kSlowestImu)
          faster += (faster.empty() ? "" : ", ") + ("`" + n + "` (" + rateText(r.topics.at(n).hz) + ")");
      out.push_back("`" + c.imuTopic + "` is at " + rateText(t.hz) + ", and LIO-SAM wants 100 Hz or more" +
                    (faster.empty() ? "" : "; faster: " + faster));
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

}  // namespace

std::string describeDataFile(const std::string& path, const Config* settings) {
  if (!fs::exists(path)) throw std::runtime_error(path + ": file not found");
  return describeRecording(path, settings);
}

std::string writeRosTopics(const std::string& path, const Config* settings, const std::string& folder) {
  const std::string text = describeDataFile(path, settings);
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
