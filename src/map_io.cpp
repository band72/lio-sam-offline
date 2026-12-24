#include "lio_sam_offline/map_io.hpp"

#include <pcl/console/print.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <stdexcept>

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

std::vector<TrajectoryPoint> readTrajectory(const fs::path& path) {
  pcl::PCLPointCloud2 raw;
  if (pcl::io::loadPCDFile(path.string(), raw) < 0) throw std::runtime_error(path.string() + ": could not be read");
  const auto offset = [&](const std::string& name, std::uint8_t type) {
    for (const auto& f : raw.fields)
      if (f.name == name && f.datatype == type) return std::size_t{f.offset};
    throw std::runtime_error(path.string() + ": missing field '" + name + "'");
  };
  const std::size_t xyz[] = {offset("x", pcl::PCLPointField::FLOAT32), offset("y", pcl::PCLPointField::FLOAT32),
                             offset("z", pcl::PCLPointField::FLOAT32)};
  const std::size_t time = offset("time", pcl::PCLPointField::FLOAT64);
  std::vector<TrajectoryPoint> out(std::size_t{raw.width} * raw.height);
  for (std::size_t i = 0; i < out.size(); ++i) {
    const auto* p = raw.data.data() + i * raw.point_step;
    for (int axis = 0; axis < 3; ++axis) {
      float v;
      std::memcpy(&v, p + xyz[axis], sizeof v);
      out[i].position[axis] = v;
    }
    std::memcpy(&out[i].time, p + time, sizeof(double));
  }
  return out;
}

}  // namespace

Map openMap(const std::string& path) {
  const QuietPcl quiet;
  if (!fs::is_directory(path)) return {readCloud(path), {}};
  const fs::path dir = path, poses = dir / "transformations.pcd";
  Map map{readCloud(dir / "GlobalMap.pcd"), {}};
  if (fs::exists(poses)) map.trajectory = readTrajectory(poses);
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

}  // namespace lio_sam_offline
