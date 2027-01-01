#include "lio_sam_offline/las.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <stdexcept>

#include "coordinates.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

constexpr std::size_t kHeader = 375, kVlrHeader = 54, kPoint = 30;  // LAS 1.4, point format 6
constexpr double kScale = 0.001;

// Little-endian, like every computer this runs on.
template <class T>
void put(std::string& to, std::size_t at, T value) {
  std::memcpy(&to[at], &value, sizeof value);
}

// GPS time less 1e9 s, as LAS stores it. 0 if the recording's clock does not look like today's Unix time.
double gpsTime(const TrajectoryPoint& p) {
  constexpr std::int64_t k2017 = 1483228800;  // the last leap second so far; GPS has been 18 s ahead since
  const std::int64_t ns = p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9);
  const std::int64_t s = ns / 1000000000;
  if (s < k2017) return 0;
  return double(s - 315964800 + 18 - 1000000000) + double(ns % 1000000000) * 1e-9;
}

struct Elevation {
  double base, meters;
  explicit Elevation(const Map& map) : base(map.origin ? map.origin->z() : 0), meters(unitOf(map.units, map.epsg).meters) {}
  double operator()(const pcl::PointXYZI& p) const { return std::round((double(p.z) + base) / meters * 1000) / 1000; }
};

bool keeps(const ElevationFilter& f, double z) {
  const auto in = [z](const ElevationRange& r) { return z >= r.low && z <= r.high; };
  return (!f.only || in(*f.only)) && !(f.without && in(*f.without));
}

}  // namespace

ElevationRange elevationsOf(const Map& map) {
  if (!map.cloud || map.cloud->empty()) throw std::runtime_error("the map has no points");
  ElevationRange r{std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
  const Elevation elevation(map);
  for (const auto& p : *map.cloud) {
    const double z = elevation(p);
    r.low = std::min(r.low, z), r.high = std::max(r.high, z);
  }
  return r;
}

std::size_t pointsLeft(const Map& map, const ElevationFilter& filter) {
  if (!map.cloud) return 0;
  const Elevation elevation(map);
  return std::count_if(map.cloud->begin(), map.cloud->end(), [&](const auto& p) { return keeps(filter, elevation(p)); });
}

Map clip(const Map& map, const ElevationFilter& filter) {
  if (!filter.only && !filter.without) return map;
  for (const auto& r : {filter.only, filter.without})
    if (r && !(r->low <= r->high)) throw std::runtime_error("the first elevation must not be above the second");
  const ElevationRange all = elevationsOf(map);
  Map out = map;
  out.cloud.reset(new MapCloud);
  out.cloud->reserve(pointsLeft(map, filter));
  const Elevation elevation(map);
  std::size_t i = 0;
  const auto take = [&](std::size_t n) {
    const std::size_t before = out.cloud->size();
    for (const std::size_t end = std::min(i + n, map.cloud->size()); i < end; ++i)
      if (keeps(filter, elevation((*map.cloud)[i]))) out.cloud->push_back((*map.cloud)[i]);
    return std::uint32_t(out.cloud->size() - before);
  };
  for (auto part : {&KeyframeSize::corners, &KeyframeSize::surfaces})
    for (auto& s : out.sizes) s.*part = take(s.*part);
  take(map.cloud->size());  // all of them, if the map does not record its keyframes
  if (out.cloud->empty()) {
    char text[120];
    std::snprintf(text, sizeof text, "no points are left: the map's elevations run from %.2f to %.2f %s", all.low, all.high,
                  unitOf(map.units, map.epsg).label);
    throw std::runtime_error(text);
  }
  return out;
}

std::string describeFrame(const Map& map) {
  return std::string(!map.origin     ? "not in survey coordinates"
                     : map.epsg == 0 ? "in survey coordinates whose system is not named"
                                     : "in EPSG:" + std::to_string(map.epsg)) +
         ", in " + unitOf(map.units, map.epsg).name;
}

std::string describePoints(const Map& map, const Map& clipped, const ElevationFilter& filter) {
  std::string out =
      std::to_string(clipped.cloud->size()) + " of " + std::to_string(map.cloud->size()) + " points, " + describeFrame(map);
  const auto say = [&](const char* what, const std::optional<ElevationRange>& r) {
    if (!r) return;
    char text[120];
    std::snprintf(text, sizeof text, ", %s elevations from %.3f to %.3f", what, r->low, r->high);
    out += text;
  };
  say("only", filter.only), say("without", filter.without);
  return out;
}

void exportLas(const Map& map, const std::string& path) {
  if (!map.cloud || map.cloud->empty()) throw std::runtime_error("there are no points to export");
  const auto& cloud = *map.cloud;
  const std::string wkt = map.origin && map.epsg != 0 ? crsWkt(map.epsg, map.units) + '\0' : "";
  const Eigen::Vector3d origin = map.origin.value_or(Eigen::Vector3d::Zero());

  const double meters = unitOf(map.units, map.epsg).meters;

  // Whole thousandths from `offset`, so that the header's limits are exactly those of the points.
  Eigen::Vector3f low = cloud[0].getVector3fMap(), high = low;
  for (const auto& p : cloud) low = low.cwiseMin(p.getVector3fMap()), high = high.cwiseMax(p.getVector3fMap());
  const auto full = [&](const Eigen::Vector3f& p) -> Eigen::Vector3d { return (p.cast<double>() + origin) / meters; };
  const Eigen::Vector3d offset = full(low).array().floor();
  if (!((full(high) - offset).maxCoeff() < 2e6)) throw std::runtime_error("the map is too large for a LAS file");
  const auto grid = [&](const Eigen::Vector3f& p) -> Eigen::Array3i {
    return ((full(p) - offset).array() / kScale).round().cast<int>();
  };
  const Eigen::Vector3d least = grid(low).cast<double>().matrix() * kScale + offset,
                        most = grid(high).cast<double>().matrix() * kScale + offset;

  std::vector<double> times;  // one per keyframe
  if (map.sizes.size() == map.trajectory.size())
    for (const auto& p : map.trajectory) times.push_back(gpsTime(p));
  const bool timed = !times.empty() && std::find(times.begin(), times.end(), 0) == times.end();

  std::string head(kHeader, '\0');
  const std::time_t now = std::time(nullptr);
  std::tm day{};
  platform::utcTime(&now, &day);
  head.replace(0, 4, "LASF");
  put<std::uint16_t>(head, 6, timed ? 1 | 16 : 16);  // adjusted standard GPS time; coordinate system as WKT
  head[24] = 1, head[25] = 4;
  head.replace(26, 10, "EXTRACTION");
  head.replace(58, 15, "lio-sam-offline");
  put<std::uint16_t>(head, 90, std::uint16_t(day.tm_yday + 1));
  put<std::uint16_t>(head, 92, std::uint16_t(day.tm_year + 1900));
  put<std::uint16_t>(head, 94, kHeader);
  put<std::uint32_t>(head, 96, std::uint32_t(kHeader + (wkt.empty() ? 0 : kVlrHeader + wkt.size())));
  put<std::uint32_t>(head, 100, wkt.empty() ? 0 : 1);
  head[104] = 6;
  put<std::uint16_t>(head, 105, kPoint);
  for (int i = 0; i < 3; ++i) {
    put(head, 131 + 8 * i, kScale);
    put(head, 155 + 8 * i, offset[i]);
    put(head, 179 + 16 * i, most[i]);
    put(head, 187 + 16 * i, least[i]);
  }
  put<std::uint64_t>(head, 247, cloud.size());
  put<std::uint64_t>(head, 255, cloud.size());  // all are first returns
  if (!wkt.empty()) {
    std::string vlr(kVlrHeader, '\0');
    vlr.replace(2, 15, "LASF_Projection");
    put<std::uint16_t>(vlr, 18, 2112);  // OGC coordinate system WKT
    put<std::uint16_t>(vlr, 20, std::uint16_t(wkt.size()));
    vlr.replace(22, 21, "Coordinate system WKT");
    head += vlr + wkt;
  }

  writeFile(path, [&](std::ostream& out) {
    out << head;
    std::string block;
    // The cloud holds every keyframe's corners in turn, then every keyframe's surfaces.
    std::size_t keyframe = 0, left = timed ? map.sizes[0].corners : 0;
    auto part = &KeyframeSize::corners;
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      if (timed) {
        while (left == 0) {
          if (++keyframe == map.sizes.size()) keyframe = 0, part = &KeyframeSize::surfaces;
          left = map.sizes[keyframe].*part;
        }
        --left;
      }
      const std::size_t at = block.size();
      block.resize(at + kPoint);
      const Eigen::Array3i xyz = grid(cloud[i].getVector3fMap());
      for (int k = 0; k < 3; ++k) put<std::int32_t>(block, at + 4 * k, xyz[k]);
      const float intensity = cloud[i].intensity;
      put(block, at + 12, std::uint16_t(std::isfinite(intensity) ? std::clamp(intensity, 0.f, 65535.f) : 0));
      block[at + 14] = 0x11;  // return 1 of 1
      put(block, at + 22, timed ? times[keyframe] : 0.0);
      if (block.size() >= kPoint * 100000 || i + 1 == cloud.size()) out << block, block.clear();
    }
  });
}

std::optional<Eigen::Vector3d> shiftOf(const Map& map) {
  if (!map.origin || map.origin->isZero()) return std::nullopt;
  return *map.origin / unitOf(map.units, map.epsg).meters;
}

void exportMap(const Map& map, const std::string& path) {
  if (!map.cloud) throw std::runtime_error("there are no points to export");
  std::string ext = std::filesystem::path(path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
  if (ext == ".las") return exportLas(map, path);
  if (ext != ".ply" && ext != ".pcd")
    throw std::runtime_error(
        path +
        ": choose a .las, .ply or .pcd file name for the map's points, or .csv, .sbet, .tum, .dxf, .kml or .geojson for the path");
  const double meters = unitOf(map.units, map.epsg).meters;
  if (meters == 1) return exportCloud(*map.cloud, path);
  MapCloud scaled = *map.cloud;
  for (auto& p : scaled) p.getVector3fMap() = (p.getVector3fMap().cast<double>() / meters).cast<float>();
  exportCloud(scaled, path);
}

}  // namespace lio_sam_offline
