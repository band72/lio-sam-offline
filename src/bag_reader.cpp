#include "lio_sam_offline/bag_reader.hpp"

#include <yaml-cpp/yaml.h>
#include <zstd.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <regex>
#include <set>
#include <stdexcept>

#include "../plugins/sensors/sensors.hpp"
#include "bag_source.hpp"
#include "platform.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;
namespace {

constexpr const char* kImu = "sensor_msgs/msg/Imu";
constexpr const char* kGnss = "sensor_msgs/msg/NavSatFix";

using Sources = std::vector<std::unique_ptr<BagSource>>;

// "mcap", "db3" or "bag" from the name, also if compressed or not finished; empty if none of them.
std::string formatOf(const fs::path& path) {
  fs::path p = path;
  if (p.extension() == ".zstd" || p.extension() == ".active") p = p.stem();
  const std::string e = p.extension().string();
  return e == ".mcap" || e == ".db3" || e == ".bag" ? e.substr(1) : "";
}

// A file that is gone once closed.
struct Unpacked {
  std::string path = (fs::temp_directory_path() / "lio-sam-XXXXXX").string();
  ~Unpacked() {
    std::error_code ignored;
    fs::remove(path, ignored);
  }
};
void unpackZstd(const std::string& from, Unpacked& to) {
  if (!platform::makeTempFile(to.path))
    throw std::runtime_error(from + ": no room to decompress it in " + fs::temp_directory_path().string());
  std::ifstream in(from, std::ios::binary);
  std::ofstream out(to.path, std::ios::binary);
  const std::unique_ptr<ZSTD_DStream, decltype(&ZSTD_freeDStream)> stream(ZSTD_createDStream(), ZSTD_freeDStream);
  std::vector<char> packed(ZSTD_DStreamInSize()), plain(ZSTD_DStreamOutSize());
  std::size_t more = 1;  // 0 at the end of a frame
  while (in.read(packed.data(), std::streamsize(packed.size())), in.gcount() > 0) {
    ZSTD_inBuffer i{packed.data(), std::size_t(in.gcount()), 0};
    while (i.pos < i.size) {
      ZSTD_outBuffer o{plain.data(), plain.size(), 0};
      more = ZSTD_decompressStream(stream.get(), &o, &i);
      if (ZSTD_isError(more)) throw std::runtime_error(from + ": the compressed recording is damaged");
      out.write(plain.data(), std::streamsize(o.pos));
    }
  }
  if (more != 0) throw std::runtime_error(from + ": the compressed recording is incomplete");
  if (!out.flush()) throw std::runtime_error(from + ": no room to decompress it in " + fs::temp_directory_path().string());
}

std::unique_ptr<BagSource> openAs(const std::string& path, const std::string& name) {
  std::ifstream in(path, std::ios::binary);
  if (!in || fs::is_directory(path)) throw std::runtime_error(name + ": file not found or not readable");
  char start[16] = {};
  in.read(start, sizeof start);
  const auto is = [&](const char* magic) { return std::memcmp(start, magic, std::strlen(magic)) == 0; };
  if (in.gcount() == 0) throw std::runtime_error(name + ": the file is empty");
  if (is("\x89MCAP")) return openMcap(path, name);
  if (is("SQLite format 3")) return openSqlite(path, name);
  if (is("#ROSBAG V2.0\n")) return openRos1(path, name);
  if (is("#ROSBAG")) throw std::runtime_error(name + ": this old ROS 1 format is not supported; run 'rosbag migrate' first");
  if (is("\x28\xB5\x2F\xFD")) {
    Unpacked plain;  // its name goes at the end of this block; the open file stays until it is closed
    unpackZstd(name, plain);
    return openAs(plain.path, name);
  }
  throw std::runtime_error(name + ": not a recording; expected .mcap, .db3 or .bag");
}

// The files that metadata.yaml of a ROS 2 recording lists, or nothing.
std::vector<fs::path> listedParts(const fs::path& folder) {
  std::vector<fs::path> out;
  if (!fs::exists(folder / "metadata.yaml")) return out;
  try {
    const auto info = YAML::LoadFile((folder / "metadata.yaml").string())["rosbag2_bagfile_information"];
    // Early versions put the folder's name in front.
    if (info)
      for (const auto& f : info["relative_file_paths"]) out.push_back(folder / fs::path(f.as<std::string>()).filename());
  } catch (const YAML::Exception&) {
    return {};
  }
  // The files may have been renamed or converted since.
  if (std::none_of(out.begin(), out.end(), [](const fs::path& p) { return fs::exists(p); })) return {};
  return out;
}

// The name without what differs between parts: "walk" for walk_2.db3, and for walk_2024-05-01-10-20-30_2.bag from
// 'rosbag record --split'. Empty if there is no part number.
std::string partName(const fs::path& path) {
  static const std::regex pattern(R"(^(.*?)(_?\d{4}(-\d\d){5})?_\d+(\.(mcap|db3|bag)(\.zstd|\.active)?)$)");
  std::smatch m;
  const std::string name = path.filename().string();
  return std::regex_match(name, m, pattern) ? "|" + m[1].str() + m[4].str().substr(0, 4) : "";
}

// In order of time. Parts follow each other at once; separate recordings do not.
constexpr std::int64_t kLongestGap = 2000000000;
void sortByTime(Sources& s) {
  std::stable_sort(s.begin(), s.end(), [](const auto& a, const auto& b) { return a->start < b->start; });
}
bool follows(const BagSource& a, const BagSource& b) { return std::abs(b.start - a.end) <= kLongestGap; }

Sources openAll(const std::vector<fs::path>& files) {
  Sources out;
  for (const auto& f : files) out.push_back(openBagFile(f.string()));
  sortByTime(out);
  return out;
}

Sources openRecording(const std::string& path) {
  const bool folder = fs::is_directory(path);
  const fs::path in = folder                                 ? fs::path(path)
                      : fs::path(path).parent_path().empty() ? fs::path(".")
                                                             : fs::path(path).parent_path();
  const auto listed = listedParts(in);
  const auto isThis = [&](const fs::path& p) { return p.filename() == fs::path(path).filename(); };
  if (!folder && !fs::exists(path)) throw std::runtime_error(path + ": file not found");
  if (!listed.empty() && (folder || std::any_of(listed.begin(), listed.end(), isThis))) return openAll(listed);

  const std::string part = partName(path);
  if (!folder && part.empty()) return openAll({path});
  std::vector<fs::path> files;
  for (const auto& entry : fs::directory_iterator(in)) {
    std::error_code ignored;
    if (!entry.is_regular_file(ignored) || formatOf(entry.path()).empty() || entry.file_size(ignored) == 0) continue;
    if (folder || partName(entry.path()) == part) files.push_back(entry.path());
  }
  if (!folder) {
    if (std::none_of(files.begin(), files.end(), isThis)) return openAll({path});  // says what is wrong with it
    Sources all = openAll(files);
    std::size_t first = 0;
    while (!isThis(all[first]->file)) ++first;
    std::size_t last = first;
    while (first > 0 && follows(*all[first - 1], *all[first])) --first;
    while (last + 1 < all.size() && follows(*all[last], *all[last + 1])) ++last;
    return {std::make_move_iterator(all.begin() + std::ptrdiff_t(first)),
            std::make_move_iterator(all.begin() + std::ptrdiff_t(last) + 1)};
  }

  // The same recording may be there in several formats.
  for (const char* format : {"mcap", "db3", "bag"}) {
    std::vector<fs::path> same;
    std::copy_if(files.begin(), files.end(), std::back_inserter(same), [&](const fs::path& f) { return formatOf(f) == format; });
    if (same.empty()) continue;
    Sources all = openAll(same);
    for (std::size_t i = 1; i < all.size(); ++i)
      if (!follows(*all[i - 1], *all[i]))
        throw std::runtime_error(path + ": holds separate recordings (" + fs::path(all[i - 1]->file).filename().string() +
                                 " and " + fs::path(all[i]->file).filename().string() + "); choose one of the files");
    return all;
  }
  throw std::runtime_error(path + ": no .mcap, .db3 or .bag file found");
}

// Topics of one type, over all files. `packets`: those with a scanner's unprocessed data.
struct Topics {
  std::set<std::string> lidar, imu, packets;
};
Topics topicsOf(const Sources& sources) {
  Topics out;
  for (const auto& s : sources)
    for (const auto& t : s->topics) {
      if (isLidarType(t.type)) out.lidar.insert(t.name);
      if (t.type == kImu) out.imu.insert(t.name);
      if (t.type.find("Packet") != std::string::npos || t.type == "velodyne_msgs/msg/VelodyneScan") out.packets.insert(t.name);
    }
  return out;
}

}  // namespace

std::unique_ptr<BagSource> openBagFile(const std::string& path) { return openAs(path, path); }

std::string ros2TypeName(const std::string& type) {
  const auto slash = type.find('/');
  if (slash == std::string::npos || type.find('/', slash + 1) != std::string::npos) return type;
  return type.substr(0, slash) + "/msg" + type.substr(slash);
}

std::vector<std::string> recordingFiles(const std::string& path) {
  std::vector<std::string> out;
  for (const auto& s : openRecording(path)) out.push_back(s->file);
  return out;
}

void readBag(const std::string& path, const BagHandlers& handlers) {
  Sources sources = openRecording(path);
  const auto wants = [&](const BagTopic& t) {
    if (isLidarType(t.type)) return handlers.onLidar && t.name == handlers.lidarTopic;
    if (t.type == kImu) return handlers.onImu && t.name == handlers.imuTopic;
    if (t.type == kGnss) return handlers.onGnss && (handlers.gnssTopic.empty() || t.name == handlers.gnssTopic);
    return false;
  };
  const Topics topics = topicsOf(sources);
  const auto missing = [&](const char* what, const std::string& topic, const std::set<std::string>& there) {
    std::string text = path + ": no " + what + " topic '" + topic + "'";
    for (const auto& t : there) text += (t == *there.begin() ? "; it has " : ", ") + t;
    if (there.empty() && !topics.packets.empty())
      text += "; " + *topics.packets.begin() + " holds the scanner's raw packets, which must be turned into point clouds first";
    else if (there.empty())
      text += std::string("; it has no ") + what + " at all, and a map needs one";
    throw std::runtime_error(text);
  };
  if (handlers.onLidar && !topics.lidar.count(handlers.lidarTopic)) missing("lidar", handlers.lidarTopic, topics.lidar);
  if (handlers.onImu && !topics.imu.count(handlers.imuTopic)) missing("IMU", handlers.imuTopic, topics.imu);

  // Where one file ends and the next starts, their messages may be mixed, so read those two side by side.
  struct Open {
    std::unique_ptr<BagSource> source;
    BagMessage message;
  };
  std::vector<Open> open;
  std::size_t next = 0;
  const auto earliest = [&] {
    return std::min_element(open.begin(), open.end(),
                            [](const Open& a, const Open& b) { return a.message.time < b.message.time; });
  };
  while (true) {
    while (next < sources.size() && (open.empty() || sources[next]->start <= earliest()->message.time)) {
      Open o{std::move(sources[next++]), {}};
      std::set<std::string> names;
      for (const auto& t : o.source->topics)
        if (wants(t)) names.insert(t.name);
      if (names.empty()) continue;
      o.source->select(names);
      if (o.source->next(o.message)) open.push_back(std::move(o));
    }
    if (open.empty()) return;
    const auto now = earliest();
    const BagMessage& m = now->message;
    if (wants(*m.topic)) {
      if (m.topic->type == kImu)
        handlers.onImu(decodeImu(m.data, m.size, m.encoding));
      else if (m.topic->type == kGnss)
        handlers.onGnss(decodeNavSatFix(m.data, m.size, m.encoding));
      else
        handlers.onLidar(decodeLidar(m.topic->type, m.data, m.size, m.encoding));
    }
    if (!now->source->next(now->message)) open.erase(now);
  }
}

void findTopics(const std::string& path, Config& config) {
  Topics topics;
  try {
    topics = topicsOf(openRecording(path));
  } catch (const std::runtime_error&) {
    return;  // reading it will say why
  }
  const auto settle = [](std::string& wanted, const std::set<std::string>& there) {
    if (!there.count(wanted) && there.size() == 1) wanted = *there.begin();
  };
  settle(config.pointCloudTopic, topics.lidar);
  settle(config.imuTopic, topics.imu);
}

std::size_t countMessages(const std::string& path, const std::string& topic) {
  std::size_t count = 0;
  try {
    for (const auto& s : openRecording(path))
      for (const auto& t : s->topics)
        if (t.name == topic) count += t.count;
  } catch (const std::runtime_error&) {
    return 0;
  }
  return count;
}

}  // namespace lio_sam_offline
