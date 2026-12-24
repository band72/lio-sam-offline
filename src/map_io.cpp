#include "lio_sam_offline/map_io.hpp"

#include <pcl/console/print.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <stdexcept>

#include "coordinates.hpp"
#include "text_file.hpp"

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

MapCloud::Ptr readCloud(const fs::path& path) {
  const std::string ext = extension(path);
  if (ext != ".pcd" && ext != ".ply") throw std::runtime_error(path.string() + ": expected a .pcd or .ply file");
  if (!fs::is_regular_file(path)) throw std::runtime_error(path.string() + ": file not found");
  MapCloud::Ptr cloud(new MapCloud);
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
void readKeyframes(const fs::path& path, Map& map) {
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
  if (total != map.cloud->size() || sizes.size() != map.trajectory.size()) return;
  map.sizes = std::move(sizes);
  if (times.size() != map.trajectory.size()) return;
  for (std::size_t k = 0; k < times.size(); ++k)
    if (std::abs(double(times[k]) * 1e-9 - map.trajectory[k].time) < 1e-3) map.trajectory[k].timeNs = times[k];
}

}  // namespace

Map openMap(const std::string& path) {
  const QuietPcl quiet;
  Map map;
  const fs::path dir = path, poses = dir / "transformations.pcd";
  const bool folder = fs::is_directory(dir);
  map.cloud = readCloud(folder ? dir / "GlobalMap.pcd" : dir);
  if (!folder) return map;
  bool hasAttitude = false;
  if (fs::exists(poses)) map.trajectory = readTrajectory(poses, hasAttitude);
  if (hasAttitude && fs::exists(dir / "keyframes.csv")) readKeyframes(dir / "keyframes.csv", map);
  if (fs::exists(dir / "origin.csv"))
    readLines((dir / "origin.csv").string(), [&](std::size_t n, const std::string& line) {
      const auto cells = splitCells(line);
      if (n == 2 && !cells.at(0).empty()) map.origin = {std::stod(cells.at(0)), std::stod(cells.at(1)), std::stod(cells.at(2))};
      if (n == 2 && cells.size() > 3 && !cells[3].empty()) map.epsg = std::stoi(cells[3]);
      if (n == 2 && cells.size() > 4) map.units = unitsFrom(cells[4]);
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
  }
  return map;
}

void exportCloud(const MapCloud& cloud, const std::string& path) {
  const std::string ext = extension(path);
  if (ext != ".pcd" && ext != ".ply") throw std::runtime_error(path + ": choose a .pcd or .ply file name");
  if (cloud.empty()) throw std::runtime_error("there are no points to export");
  const std::string partial = path + ".partial" + std::to_string(getpid());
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
  if (!fs::is_directory(existing) || access(existing.c_str(), W_OK | X_OK) != 0)
    throw std::runtime_error(dir + ": cannot write in " + existing.string());
}

Eigen::Vector3d chooseOrigin(const Eigen::Vector3d& near) {
  if (near.cwiseAbs().maxCoeff() < 10000) return Eigen::Vector3d::Zero();
  return (near / 100).array().round() * 100 + 0.0;  // not -0
}

Eigen::Isometry3d TrajectoryPoint::transform() const {
  using Eigen::AngleAxisd, Eigen::Vector3d;
  return Eigen::Translation3d(position) * AngleAxisd(rollPitchYaw.z(), Vector3d::UnitZ()) *
         AngleAxisd(rollPitchYaw.y(), Vector3d::UnitY()) * AngleAxisd(rollPitchYaw.x(), Vector3d::UnitX());
}

void saveMap(const Map& map, const std::string& dir) {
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
  if (!map.unadjusted.empty()) saveTrajectory(map.unadjusted, at("unadjusted.pcd"));
  if (!map.landmarks.empty()) writeLandmarks(map, at("landmarks.csv"));
  exportCloud(*map.cloud, at("GlobalMap.pcd"));  // last: a folder that has it is complete
}

void exportTrajectory(const Map& map, const std::string& path) {
  if (map.trajectory.empty()) throw std::runtime_error("this map has no trajectory to export");
  const Eigen::Vector3d origin = map.origin.value_or(Eigen::Vector3d::Zero());
  std::vector<Eigen::Vector3d> places;
  if (map.origin && map.epsg != 0) {
    for (const auto& t : map.trajectory) places.push_back(t.position + origin);
    places = fromGrid(places, map.epsg);
  }
  const double metres = unitOf(map.units, map.epsg).metres;
  std::string text = std::string("time,x,y,z,roll,pitch,yaw") + (places.empty() ? "\n" : ",latitude,longitude\n");
  for (std::size_t i = 0; i < map.trajectory.size(); ++i) {
    const auto& t = map.trajectory[i];
    const Eigen::Vector3d p = (t.position + origin) / metres, &a = t.rollPitchYaw;
    text += format("%.6f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f", t.time, p.x(), p.y(), p.z(), a.x(), a.y(), a.z());
    text += places.empty() ? "\n" : format(",%.9f,%.9f\n", places[i].x(), places[i].y());
  }
  writeFile(path, text);
}

}  // namespace lio_sam_offline
