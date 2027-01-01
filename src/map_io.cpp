#include "lio_sam_offline/map_io.hpp"

#include <pcl/console/print.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <future>
#include <stdexcept>

#include "text_file.hpp"
#include "track_file.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;
namespace {

std::string extension(const fs::path& path) {
  std::string ext = path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
  return ext;
}

// PCL prints notes about harmless extras (such as the camera record it writes to PLY itself).
struct QuietPcl {
  pcl::console::VERBOSITY_LEVEL before = pcl::console::getVerbosityLevel();
  QuietPcl() { pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS); }
  ~QuietPcl() { pcl::console::setVerbosityLevel(before); }
};

// PCL believes what the header of a PCD says, and ends the program if it cannot be so.
void checkPcd(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::error_code error;
  const double bytes = double(fs::file_size(path, error));
  if (!in || error) return;  // PCL says so
  const auto refuse = [&](const char* what) { throw std::runtime_error(path.string() + ": the header is damaged: " + what); };
  std::vector<double> sizes, counts;
  double points = 0, width = 0, height = 1;
  std::string line, data;
  for (int i = 0; i < 100 && data.empty() && std::getline(in, line); ++i) {
    std::istringstream words(line);
    std::string key;
    words >> key;
    double v;
    if (key == "SIZE")
      while (words >> v) sizes.push_back(v);
    else if (key == "COUNT")
      while (words >> v) counts.push_back(v);
    else if (key == "WIDTH")
      words >> width;
    else if (key == "HEIGHT")
      words >> height;
    else if (key == "POINTS")
      words >> points;
    else if (key == "DATA")
      words >> data;
  }
  double step = 0;
  for (std::size_t i = 0; i < sizes.size(); ++i) {
    const double count = i < counts.size() ? counts[i] : 1;
    if (sizes[i] != 1 && sizes[i] != 2 && sizes[i] != 4 && sizes[i] != 8) refuse("a field of an impossible size");
    if (!(count >= 1 && count <= 1e6)) refuse("a field of an impossible count");
    step += sizes[i] * count;
  }
  if (step > 1e6) refuse("points of an impossible size");
  points = std::max(points, width * height);
  // Text takes at least two bytes a point; packed data cannot grow more than some 300 times.
  const double most = data == "binary" ? bytes / std::max(step, 1.0) : data == "binary_compressed" ? 300 * bytes : bytes;
  if (!(points >= 0 && points <= most)) refuse("more points than the file can hold");
}

MapCloud::Ptr readCloud(const fs::path& path) {
  const std::string ext = extension(path);
  if (ext != ".pcd" && ext != ".ply") throw std::runtime_error(path.string() + ": expected a .pcd or .ply file");
  if (!fs::is_regular_file(path)) throw std::runtime_error(path.string() + ": file not found");
  MapCloud::Ptr cloud(new MapCloud);
  if (ext == ".pcd") checkPcd(path);
  const int status = ext == ".pcd" ? pcl::io::loadPCDFile(path.string(), *cloud) : pcl::io::loadPLYFile(path.string(), *cloud);
  if (status < 0) throw std::runtime_error(path.string() + ": could not be read");
  cloud->is_dense = false;  // do not trust the file: check every point
  pcl::Indices kept;
  pcl::removeNaNFromPointCloud(*cloud, *cloud, kept);
  if (cloud->empty()) throw std::runtime_error(path.string() + ": the map has no points");
  return cloud;
}

// Files without roll, pitch and yaw can be shown, but not adjusted: `hasAttitude` is then false.
std::vector<TrajectoryPoint> readTrajectory(const fs::path& path, bool& hasAttitude) {
  checkPcd(path);
  pcl::PCLPointCloud2 raw;
  if (pcl::io::loadPCDFile(path.string(), raw) < 0) throw std::runtime_error(path.string() + ": could not be read");
  const auto offset = [&](const std::string& name, std::uint8_t type) {
    for (const auto& f : raw.fields)
      if (f.name == name && f.datatype == type) return std::size_t{f.offset};
    throw std::runtime_error(path.string() + ": missing field '" + name + "'");
  };
  hasAttitude = std::any_of(raw.fields.begin(), raw.fields.end(), [](const auto& f) { return f.name == "yaw"; });
  std::vector<std::size_t> values;
  for (const char* name : {"x", "y", "z", "roll", "pitch", "yaw"})
    if (values.size() < 3 || hasAttitude) values.push_back(offset(name, pcl::PCLPointField::FLOAT32));
  const std::size_t time = offset("time", pcl::PCLPointField::FLOAT64);
  std::vector<TrajectoryPoint> out(std::size_t{raw.width} * raw.height);
  for (std::size_t i = 0; i < out.size(); ++i) {
    const auto* p = raw.data.data() + i * raw.point_step;
    for (std::size_t k = 0; k < values.size(); ++k) {
      float v;
      std::memcpy(&v, p + values[k], sizeof v);
      (k < 3 ? out[i].position[k] : out[i].rollPitchYaw[k - 3]) = v;
    }
    std::memcpy(&out[i].time, p + time, sizeof(double));
  }
  return out;
}

// Same fields as LIO-SAM's transformations.pcd.
void saveTrajectory(const std::vector<TrajectoryPoint>& trajectory, const std::string& path) {
  pcl::PCLPointCloud2 out;
  const char* names[] = {"x", "y", "z", "intensity", "roll", "pitch", "yaw", "time"};
  for (int i = 0; i < 8; ++i) {
    pcl::PCLPointField f;
    f.name = names[i];
    f.offset = 4 * i;
    f.datatype = i < 7 ? pcl::PCLPointField::FLOAT32 : pcl::PCLPointField::FLOAT64;
    f.count = 1;
    out.fields.push_back(f);
  }
  out.height = 1;
  out.width = static_cast<std::uint32_t>(trajectory.size());
  out.point_step = 7 * sizeof(float) + sizeof(double);
  out.row_step = out.point_step * out.width;
  out.is_dense = true;
  out.data.resize(out.row_step);
  for (std::size_t i = 0; i < trajectory.size(); ++i) {
    const auto p = trajectory[i].position.cast<float>().eval(), a = trajectory[i].rollPitchYaw.cast<float>().eval();
    const float values[] = {p.x(), p.y(), p.z(), float(i), a.x(), a.y(), a.z()};
    const double time = trajectory[i].time;
    auto* at = out.data.data() + i * out.point_step;
    std::memcpy(at, values, sizeof values);
    std::memcpy(at + sizeof values, &time, sizeof time);
  }
  if (pcl::PCDWriter().writeBinary(path, out) < 0) throw std::runtime_error(path + ": could not be written");
}

// Leaves the map as it is if the file does not describe it, for example because its cloud was replaced.
void readKeyframes(const fs::path& path, Map& map, bool withCloud) {
  std::vector<KeyframeSize> sizes;
  std::vector<std::int64_t> times;
  std::size_t total = 0;
  readLines(path.string(), [&](std::size_t n, const std::string& line) {
    if (n == 1) return;
    const auto cells = splitCells(line);
    sizes.push_back({std::uint32_t(std::stoul(cells.at(0))), std::uint32_t(std::stoul(cells.at(1)))});
    total += std::size_t{sizes.back().corners} + sizes.back().surfaces;
    if (cells.size() > 2) times.push_back(std::stoll(cells[2]));  // missing in older maps
  });
  if ((withCloud && total != map.cloud->size()) || sizes.size() != map.trajectory.size()) return;
  map.sizes = std::move(sizes);
  if (times.size() != map.trajectory.size()) return;
  for (std::size_t k = 0; k < times.size(); ++k)
    if (std::abs(double(times[k]) * 1e-9 - map.trajectory[k].time) < 1e-3) map.trajectory[k].timeNs = times[k];
}

void readScans(const fs::path& path, Map& map) {
  readLines(path.string(), [&](std::size_t n, const std::string& line) {
    if (n == 1) return;
    const auto cells = splitCells(line);
    const auto value = [&](std::size_t i) { return std::stod(cells.at(i)); };
    TrajectoryPoint p{0, {value(2), value(3), value(4)}, {value(5), value(6), value(7)}};
    map.scans.push_back({std::stoll(cells.at(0)), std::uint32_t(std::stoul(cells.at(1))), p.transform()});
  });
  for (std::size_t i = 0; i < map.scans.size(); ++i)
    if (map.scans[i].after >= map.trajectory.size() || (i > 0 && map.scans[i].after < map.scans[i - 1].after))
      return map.scans.clear();  // of another path
}

void readAccuracy(const fs::path& path, Map& map) {
  readLines(path.string(), [&](std::size_t n, const std::string& line) {
    if (n == 1) return;
    const auto cells = splitCells(line);
    const auto value = [&](std::size_t i) { return std::stod(cells.at(i)); };
    map.accuracy.push_back({{value(0), value(1), value(2)}, {value(3), value(4), value(5)}});
  });
  if (map.accuracy.size() != map.trajectory.size()) map.accuracy.clear();
}

// A PLY with coordinates in doubles, such as full survey coordinates, which would be lost in the map's floats: they are
// read about an origin. False for any other file.
bool readFullPly(const fs::path& path, Map& map) {
  if (extension(path) != ".ply" || !fs::is_regular_file(path)) return false;
  pcl::PCLPointCloud2 raw;
  if (pcl::io::loadPLYFile(path.string(), raw) < 0) return false;
  int at[3] = {-1, -1, -1}, intensity = -1;
  for (const auto& f : raw.fields) {
    for (int k = 0; k < 3; ++k)
      if (f.name == std::string(1, "xyz"[k]) && f.datatype == pcl::PCLPointField::FLOAT64) at[k] = int(f.offset);
    if (f.name == "intensity" && f.datatype == pcl::PCLPointField::FLOAT32) intensity = int(f.offset);
  }
  if (at[0] < 0 || at[1] < 0 || at[2] < 0) return false;
  double meters = 1;
  std::ifstream in(path, std::ios::binary);
  std::string line;
  for (int i = 0; i < 40 && std::getline(in, line) && line.rfind("end_header", 0) != 0; ++i)
    if (line.rfind("comment", 0) == 0 && line.find("in US survey feet") != std::string::npos)
      meters = 1200.0 / 3937, map.units = Units::UsSurveyFeet;
  map.cloud.reset(new MapCloud);
  for (std::size_t i = 0; i < std::size_t{raw.width} * raw.height; ++i) {
    const auto* p = raw.data.data() + i * raw.point_step;
    Eigen::Vector3d full;
    for (int k = 0; k < 3; ++k) std::memcpy(&full[k], p + at[k], sizeof(double));
    full *= meters;
    if (!full.allFinite()) continue;
    if (!map.origin) map.origin = chooseOrigin(full);
    const Eigen::Vector3d local = full - *map.origin;
    pcl::PointXYZI point;
    point.x = float(local.x()), point.y = float(local.y()), point.z = float(local.z());
    point.intensity = 0;
    if (intensity >= 0) std::memcpy(&point.intensity, p + intensity, sizeof(float));
    map.cloud->push_back(point);
  }
  if (map.cloud->empty()) throw std::runtime_error(path.string() + ": the map has no points");
  return true;
}

Map open(const std::string& path, bool withCloud) {
  const QuietPcl quiet;
  Map map;
  // At the same time, because hashing a large map takes a while too.
  std::future<std::vector<std::string>> outside;
  if (withCloud && fs::exists(fs::path(path) / kAuditFile)) {
    map.audit = readTrail(path);
    outside = std::async(std::launch::async, [trail = map.audit, path] {
      auto problems = checkTrail(trail);
      for (auto& p : checkFiles(trail, path)) problems.push_back(std::move(p));
      return problems;
    });
  }
  const fs::path dir = path, poses = dir / "transformations.pcd";
  const bool folder = fs::is_directory(dir);
  if (withCloud && !folder && readFullPly(dir, map)) return map;
  if (withCloud)
    map.cloud = readCloud(folder ? dir / "GlobalMap.pcd" : dir);
  else if (!folder || !fs::exists(poses))
    throw std::runtime_error(path + ": not a map folder with a trajectory");
  else
    map.cloud.reset(new MapCloud);
  if (!folder) return map;
  bool hasAttitude = false;
  if (fs::exists(poses)) map.trajectory = readTrajectory(poses, hasAttitude);
  if (hasAttitude && fs::exists(dir / "keyframes.csv")) readKeyframes(dir / "keyframes.csv", map, withCloud);
  if (hasAttitude && fs::exists(dir / "scans.csv")) readScans(dir / "scans.csv", map);
  if (hasAttitude && fs::exists(dir / "accuracy.csv")) readAccuracy(dir / "accuracy.csv", map);
  if (fs::exists(dir / "origin.csv"))
    readLines((dir / "origin.csv").string(), [&](std::size_t n, const std::string& line) {
      const auto cells = splitCells(line);
      if (n == 2 && !cells.at(0).empty()) map.origin = {std::stod(cells.at(0)), std::stod(cells.at(1)), std::stod(cells.at(2))};
      if (n == 2 && cells.size() > 3 && !cells[3].empty()) map.epsg = std::stoi(cells[3]);
      if (n == 2 && cells.size() > 4) map.units = unitsFrom(cells[4]);
    });
  const bool remembered = fs::exists(dir / "history.csv");
  std::vector<std::pair<std::string, std::size_t>> marked;  // sightings from before the rebuild: landmark, keyframe
  bool allMarked = false;                                   // by a version that did not note which
  if (remembered)
    readLines((dir / "history.csv").string(), [&](std::size_t n, const std::string& line) {
      const auto cells = splitCells(line);
      if (n == 1) return;
      const auto cell = [&](std::size_t i) { return i < cells.size() ? cells[i] : std::string(); };
      if (cells[0] == "before_rebuild") {
        marked.emplace_back(cells.at(1), std::stoul(cells.at(2)));
        return;
      }
      if (cells[0] == "rebuilt") {  // its cells are: which scans, spacing, scans used, scans missing, path changed since
        map.rebuilt =
            RebuildRecord{std::stod(cells.at(2)), cells.at(1) != "keyframes", std::stoul(cells.at(3)), std::stoul(cells.at(4))};
        if (cells.size() > 5)
          map.rebuilt->pathChanged = cells[5] == "1";
        else
          allMarked = true;
        return;
      }
      if (cells[0] == "localized") {  // its cells are: turn in radians, scale, times
        map.history.localized = LocalizeRecord{std::stoi(cells.at(3)), std::stod(cells.at(1)), std::stod(cells.at(2))};
        return;
      }
      auto& h = map.history;
      ShapingPoint p{cell(1), {}, !cell(4).empty()};
      if (!cell(2).empty() && !cell(3).empty())
        p.surveyed = {std::stod(cell(2)), std::stod(cell(3)), p.hasHeight ? std::stod(cell(4)) : 0};
      if (cells[0] == "corrected") h.corrected = true;
      if (cells[0] == "edited") h.edited = true;
      if (cells[0] == "edited_at") h.editedAt.push_back(p);
      if (cells[0] == "placed") h.placed = true;
      if (cells[0] == "moved_whole") h.movedWhole = true;
      if (cells[0] == "placed_by") h.placedBy.push_back(p);
      if (cells[0] == "leveled_by" || cells[0] == "levelled_by")  // old spelling
        h.leveledBy.push_back(p);
      if (cells[0] == "shaped_by") h.landmarks.push_back(p);
      if (cells[0] == "adjusted_to") h.lastAdjust.push_back(p);
      if (cells[0] == "localized_from") h.localizedFrom.push_back(p);
    });
  if (fs::exists(dir / "misclosure.csv"))
    readLines((dir / "misclosure.csv").string(), [&](std::size_t n, const std::string& line) {
      if (n != 2) return;
      const auto cells = splitCells(line);
      const auto value = [&](std::size_t i) { return std::stod(cells.at(i)); };
      map.misclosure.how = cells.at(0) == "clear"  ? Misclosure::ClearMatch
                           : cells.at(0) == "weak" ? Misclosure::WeakMatch
                           : cells.at(0) == "none" ? Misclosure::NoMatch
                                                   : Misclosure::TooShort;
      map.misclosure.error = {value(1), value(2), value(3)};
      map.misclosure.corrected = {value(4), value(5), value(6)};
      map.misclosure.length = value(7);
    });
  if (fs::exists(dir / "slam-log.csv")) map.slam = readSlamLog((dir / "slam-log.csv").string());
  if (fs::exists(dir / "loops.csv"))
    readLines((dir / "loops.csv").string(), [&](std::size_t n, const std::string& line) {
      if (n == 1) return;
      const auto cells = splitCells(line);
      const LoopLink l{std::stoul(cells.at(0)), std::stoul(cells.at(1))};
      if (std::max(l.now, l.before) >= map.trajectory.size()) throw std::runtime_error("this loop does not belong to this map");
      map.loops.push_back(l);
    });
  if (!map.sizes.empty() && fs::exists(dir / "unadjusted.pcd")) {
    auto before = readTrajectory(dir / "unadjusted.pcd", hasAttitude);
    if (hasAttitude && before.size() == map.trajectory.size()) map.unadjusted = std::move(before);
  }
  if (!map.sizes.empty() && fs::exists(dir / "landmarks.csv")) {
    map.landmarks = readLandmarks((dir / "landmarks.csv").string());
    for (const auto& l : map.landmarks)
      for (const auto& s : l.seen)
        if (s.keyframe >= map.trajectory.size())
          throw std::runtime_error((dir / "landmarks.csv").string() + ": '" + l.name + "' does not belong to this map");
    for (auto& l : map.landmarks)
      for (auto& s : l.seen)
        s.beforeRebuild =
            allMarked || std::find(marked.begin(), marked.end(), std::make_pair(l.name, s.keyframe)) != marked.end();
    if (!remembered) {  // from before this was recorded
      auto& h = map.history;
      for (const auto& l : map.landmarks)
        if (l.used) h.lastAdjust.push_back({l.name, l.surveyed, l.surveyed && l.hasHeight && l.vertical});
      if (map.origin)
        std::copy_if(h.lastAdjust.begin(), h.lastAdjust.end(), std::back_inserter(h.placedBy),
                     [](const ShapingPoint& p) { return p.surveyed.has_value(); });
      if (h.placedBy.size() < 2) h.placedBy.clear();
    }
  }
  if (outside.valid())
    if (const auto problems = outside.get(); !problems.empty()) {
      std::string all;
      for (const auto& x : problems) all += (all.empty() ? "" : " ") + x;
      record(map.audit, {"outside", all, "", "", {}, {}});
    }
  return map;
}

}  // namespace

Map openMap(const std::string& path) { return open(path, true); }
Map openPath(const std::string& folder) { return open(folder, false); }

void exportCloud(const MapCloud& cloud, const std::string& path) {
  const std::string ext = extension(path);
  if (ext != ".pcd" && ext != ".ply") throw std::runtime_error(path + ": choose a .pcd or .ply file name");
  if (cloud.empty()) throw std::runtime_error("there are no points to export");
  const std::string partial = path + ".partial" + std::to_string(platform::processId());
  int status = -1;
  std::string why = "could not be written";
  try {
    status = ext == ".pcd" ? pcl::io::savePCDFileBinary(partial, cloud) : pcl::io::savePLYFileBinary(partial, cloud);
  } catch (const pcl::PCLException& e) {
    why = e.what();
  }
  std::error_code error;
  if (status >= 0) {
    fs::rename(partial, path, error);
    if (!error) return;
    why = error.message();
  }
  fs::remove(partial, error);
  throw std::runtime_error(path + ": " + why);
}

void checkOutputFolder(const std::string& dir) {
  if (dir.empty()) throw std::runtime_error("no output folder given");
  fs::path existing = fs::absolute(dir);
  if (fs::exists(existing)) {
    if (!fs::is_directory(existing)) throw std::runtime_error(dir + ": is a file, not a folder");
    if (!fs::is_empty(existing)) throw std::runtime_error(dir + ": already contains files; choose a new or empty folder");
  }
  while (!fs::exists(existing)) existing = existing.parent_path();
  if (!fs::is_directory(existing) || !platform::canWriteIn(existing))
    throw std::runtime_error(dir + ": cannot write in " + existing.string());
}

Eigen::Vector3d chooseOrigin(const Eigen::Vector3d& nearby) {
  if (nearby.cwiseAbs().maxCoeff() < 10000) return Eigen::Vector3d::Zero();
  return (nearby / 100).array().round() * 100 + 0.0;  // not -0
}

Eigen::Isometry3d TrajectoryPoint::transform() const {
  using Eigen::AngleAxisd, Eigen::Vector3d;
  return Eigen::Translation3d(position) * AngleAxisd(rollPitchYaw.z(), Vector3d::UnitZ()) *
         AngleAxisd(rollPitchYaw.y(), Vector3d::UnitY()) * AngleAxisd(rollPitchYaw.x(), Vector3d::UnitX());
}

Eigen::Vector3d rollPitchYawOf(const Eigen::Matrix3d& r) {
  return {std::atan2(r(2, 1), r(2, 2)), std::asin(std::clamp(-r(2, 0), -1.0, 1.0)), std::atan2(r(1, 0), r(0, 0))};
}

const std::vector<std::string>& mapFiles() {
  static const std::vector<std::string> all = {"GlobalMap.pcd",  "transformations.pcd", "keyframes.csv",  "origin.csv",
                                               "misclosure.csv", "loops.csv",           "unadjusted.pcd", "scans.csv",
                                               "accuracy.csv",   "history.csv",         "landmarks.csv",  "slam-log.csv"};
  return all;
}

namespace {

AuditTrail saveAs(const Map& map, const std::string& dir, const std::string& what) {
  if (!map.cloud || map.cloud->empty()) throw std::runtime_error("the map has no points, so there is nothing to save");
  checkOutputFolder(dir);
  fs::create_directories(dir);
  const auto at = [&](const char* name) { return (fs::path(dir) / name).string(); };
  if (!map.trajectory.empty()) saveTrajectory(map.trajectory, at("transformations.pcd"));
  if (!map.sizes.empty()) {
    const bool timed = map.trajectory.size() == map.sizes.size() &&
                       std::all_of(map.trajectory.begin(), map.trajectory.end(), [](const auto& p) { return p.timeNs != 0; });
    std::string text = timed ? "corners,surfaces,time_ns\n" : "corners,surfaces\n";
    for (std::size_t k = 0; k < map.sizes.size(); ++k) {
      text += std::to_string(map.sizes[k].corners) + "," + std::to_string(map.sizes[k].surfaces);
      if (timed) text += "," + std::to_string(map.trajectory[k].timeNs);
      text += "\n";
    }
    writeFile(at("keyframes.csv"), text);
  }
  if (map.origin || map.epsg != 0 || map.units != Units::System)
    writeFile(at("origin.csv"),
              "x,y,z,epsg,units\n" +
                  (map.origin ? format("%.4f,%.4f,%.4f", map.origin->x(), map.origin->y(), map.origin->z()) : ",,") + "," +
                  (map.epsg ? std::to_string(map.epsg) : "") + "," + textOf(map.units) + "\n");
  if (const auto& m = map.misclosure; m.how != Misclosure::NotMeasured)
    writeFile(at("misclosure.csv"),
              "match,x,y,z,corrected_x,corrected_y,corrected_z,path_length\n" +
                  format("%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f\n",
                         m.how == Misclosure::ClearMatch  ? "clear"
                         : m.how == Misclosure::WeakMatch ? "weak"
                         : m.how == Misclosure::NoMatch   ? "none"
                                                          : "short",
                         m.error.x(), m.error.y(), m.error.z(), m.corrected.x(), m.corrected.y(), m.corrected.z(), m.length));
  if (!map.loops.empty()) {
    std::string text = "keyframe,earlier_keyframe\n";
    for (const auto& l : map.loops) text += std::to_string(l.now) + "," + std::to_string(l.before) + "\n";
    writeFile(at("loops.csv"), text);
  }
  if (!map.unadjusted.empty()) saveTrajectory(map.unadjusted, at("unadjusted.pcd"));
  if (!map.scans.empty()) {
    std::string text = "time_ns,after,x,y,z,roll,pitch,yaw\n";
    for (const auto& s : map.scans) {
      const Eigen::Vector3d p = s.pose.translation(), a = rollPitchYawOf(s.pose.linear());
      text += std::to_string(s.timeNs) + "," + std::to_string(s.after) +
              format(",%.5f,%.5f,%.5f,%.7f,%.7f,%.7f\n", p.x(), p.y(), p.z(), a.x(), a.y(), a.z());
    }
    writeFile(at("scans.csv"), text);
  }
  if (!map.accuracy.empty()) {
    std::string text = "sd_x,sd_y,sd_z,sd_roll,sd_pitch,sd_yaw\n";
    for (const auto& a : map.accuracy)
      text += format("%.4f,%.4f,%.4f,%.6f,%.6f,%.6f\n", a.position.x(), a.position.y(), a.position.z(), a.attitude.x(),
                     a.attitude.y(), a.attitude.z());
    writeFile(at("accuracy.csv"), text);
  }
  {
    const auto& h = map.history;
    std::string text = "what,landmark,easting,northing,height\n";
    const std::size_t nothing = text.size();
    if (h.corrected) text += "corrected,,,,\n";
    if (h.placed) text += "placed,,,,\n";
    if (h.edited) text += "edited,,,,\n";
    if (h.movedWhole) text += "moved_whole,,,,\n";
    if (const auto& l = h.localized) text += format("localized,%.12g,%.12g,%d,\n", l->turn, l->scale, l->times);
    if (const auto& r = map.rebuilt)
      text += format("rebuilt,%s,%.9g,%zu,%zu,%d\n", r->everyScan ? "all" : "keyframes", r->spacing, r->scans, r->missing,
                     int(r->pathChanged));
    const auto add = [&](const char* what, const std::vector<ShapingPoint>& points) {
      for (const auto& p : points)
        text += std::string(what) + "," + p.name +
                (p.surveyed ? format(",%.4f,%.4f,", p.surveyed->x(), p.surveyed->y()) : ",,,") +
                (p.surveyed && p.hasHeight ? format("%.4f", p.surveyed->z()) : "") + "\n";
    };
    add("placed_by", h.placedBy);
    add("leveled_by", h.leveledBy);
    add("shaped_by", h.landmarks);
    add("adjusted_to", h.lastAdjust);
    add("edited_at", h.editedAt);
    add("localized_from", h.localizedFrom);
    for (const auto& l : map.landmarks)
      for (const auto& s : l.seen)
        if (s.beforeRebuild) text += "before_rebuild," + l.name + "," + std::to_string(s.keyframe) + "\n";
    if (text.size() > nothing || !map.landmarks.empty()) writeFile(at("history.csv"), text);
  }
  if (!map.landmarks.empty()) writeLandmarks(map, at("landmarks.csv"));
  if (map.slam) writeSlamLog(*map.slam, at("slam-log.csv"));
  exportCloud(*map.cloud, at("GlobalMap.partial.pcd"));
  AuditNote note{"save", what, "", "", {}, {}};
  for (const auto& name : mapFiles()) {
    const bool points = name == "GlobalMap.pcd";
    const std::string file = at(points ? "GlobalMap.partial.pcd" : name.c_str());
    if (!fs::exists(file)) continue;
    note.files.push_back(fingerprint(file).at(0));
    note.files.back().name = name;
  }
  AuditTrail trail = map.audit;
  record(trail, note);
  writeTrail(trail, at(kAuditFile));
  fs::rename(at("GlobalMap.partial.pcd"), at("GlobalMap.pcd"));  // last: a folder that has it is complete
  return trail;
}

std::string nameOf(const std::string& dir) { return (fs::absolute(dir) / "").parent_path().filename().string(); }

}  // namespace

AuditTrail saveMap(const Map& map, const std::string& dir) { return saveAs(map, dir, "Saved as " + nameOf(dir)); }

AuditTrail replaceMap(const Map& map, const std::string& dir) {
  // GlobalMap.pcd leaves first and arrives last, because a folder that has it is complete.
  std::vector<std::string> files = mapFiles();
  files.push_back(kAuditFile);
  const fs::path folder(dir), before = folder / "previous-version";
  if (!fs::exists(folder / "GlobalMap.pcd")) return saveMap(map, dir);

  // Written completely beside the old version first, so running out of space cannot harm that.
  const fs::path fresh = folder / (".saving-" + std::to_string(platform::processId()));
  std::vector<std::pair<fs::path, fs::path>> moved;
  const auto move = [&](const fs::path& from, const fs::path& to) {
    if (!fs::exists(from)) return;
    fs::rename(from, to);
    moved.push_back({from, to});
  };
  const fs::path older = fresh / "older";  // the version that previous-version holds now
  AuditTrail trail;
  try {
    Map withOthers = map;  // the command line may have exported from the folder meanwhile
    recordForeignSteps(withOthers.audit, dir);
    trail = saveAs(withOthers, fresh.string(),
                   "Saved over " + nameOf(dir) + ". The version before is in its subfolder previous-version");
    fs::create_directory(older);
    fs::create_directories(before);
    for (const auto& f : files) move(before / f, older / f);
    for (const auto& f : files) move(folder / f, before / f);
    for (auto f = files.rbegin(); f != files.rend(); ++f) move(fresh / *f, folder / *f);
  } catch (const std::exception& e) {
    std::error_code error;
    for (auto m = moved.rbegin(); m != moved.rend() && !error; ++m) fs::rename(m->second, m->first, error);
    if (error)
      throw std::runtime_error(dir + ": could not be saved. Its files are in " + before.string() + " and " + fresh.string());
    fs::remove_all(fresh, error);
    throw std::runtime_error(dir + ": not saved, the map there is unchanged: " + e.what());
  }
  std::error_code error;
  fs::remove_all(fresh, error);
  return trail;
}

void exportTrajectory(const Map& map, const std::string& path) {
  if (map.trajectory.empty()) throw std::runtime_error("this map has no trajectory to export");
  writeTrack(trackOf(map), path, map.units);
}

}  // namespace lio_sam_offline
