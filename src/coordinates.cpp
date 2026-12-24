#include "lio_sam_offline/coordinates.hpp"

#include <proj.h>

#include <cmath>
#include <memory>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

struct Close {
  void operator()(PJ_CONTEXT* c) const { proj_context_destroy(c); }
  void operator()(PJ* p) const { proj_destroy(p); }
};
using Context = std::unique_ptr<PJ_CONTEXT, Close>;
using Object = std::unique_ptr<PJ, Close>;

std::string code(int epsg) { return "EPSG:" + std::to_string(epsg); }

Context quietContext() {
  Context c(proj_context_create());
  proj_log_level(c.get(), PJ_LOG_NONE);  // problems are thrown instead
  return c;
}

Object open(PJ_CONTEXT* c, int epsg) {
  Object crs(proj_create(c, code(epsg).c_str()));
  if (!crs) throw std::runtime_error(code(epsg) + " is not a known coordinate system");
  if (proj_get_type(crs.get()) != PJ_TYPE_PROJECTED_CRS)
    throw std::runtime_error(code(epsg) + " (" + proj_get_name(crs.get()) +
                             ") has no eastings and northings; choose a projected system, such as UTM");
  const Object axes(proj_crs_get_coordinate_system(c, crs.get()));
  double metres = 0;
  if (!axes || !proj_cs_get_axis_info(c, axes.get(), 0, nullptr, nullptr, nullptr, &metres, nullptr, nullptr, nullptr) ||
      metres != 1)
    throw std::runtime_error(code(epsg) + " (" + proj_get_name(crs.get()) + ") is not in metres; choose its version in metres");
  return crs;
}

std::vector<Eigen::Vector3d> convert(const std::vector<Eigen::Vector3d>& in, int epsg, bool toGrid) {
  const Context c = quietContext();
  const Object crs = open(c.get(), epsg);
  if (in.empty()) return {};
  if (toGrid) {
    double west, south, east, north;
    const double lat = in[0].x(), lon = in[0].y();
    if (proj_get_area_of_use(c.get(), crs.get(), &west, &south, &east, &north, nullptr) && west > -1000) {
      const bool inside = west <= east ? lon >= west - 1 && lon <= east + 1 : lon >= west - 1 || lon <= east + 1;
      if (!inside || lat < south - 1 || lat > north + 1)
        throw std::runtime_error(code(epsg) + " (" + proj_get_name(crs.get()) + ") is not made for this place");
    }
  }
  const Object raw(proj_create_crs_to_crs(c.get(), "EPSG:4326", code(epsg).c_str(), nullptr));
  const Object pj(raw ? proj_normalize_for_visualization(c.get(), raw.get()) : nullptr);  // longitude and easting first
  if (!pj) throw std::runtime_error("positions cannot be converted to " + code(epsg));
  std::vector<Eigen::Vector3d> out;
  for (const auto& p : in) {
    const PJ_COORD from = toGrid ? proj_coord(p.y(), p.x(), 0, 0) : proj_coord(p.x(), p.y(), 0, 0);
    const PJ_COORD to = proj_trans(pj.get(), toGrid ? PJ_FWD : PJ_INV, from);
    if (!std::isfinite(to.xy.x) || !std::isfinite(to.xy.y))
      throw std::runtime_error("a position cannot be converted to " + code(epsg) + ": it is outside the area it covers");
    out.push_back(toGrid ? Eigen::Vector3d(to.xy.x, to.xy.y, p.z()) : Eigen::Vector3d(to.xy.y, to.xy.x, p.z()));
  }
  return out;
}

}  // namespace

int utmZone(double latitude, double longitude) {
  const int zone = int(std::floor((longitude + 180) / 6)) % 60 + 1;
  return (latitude < 0 ? 32700 : 32600) + zone;
}

std::string crsName(int epsg) {
  const Context c = quietContext();
  return proj_get_name(open(c.get(), epsg).get());
}

std::string crsWkt(int epsg) {
  const Context c = quietContext();
  const Object crs = open(c.get(), epsg);
  const char* options[] = {"MULTILINE=NO", nullptr};
  const char* text = proj_as_wkt(c.get(), crs.get(), PJ_WKT1_GDAL, options);
  if (!text) throw std::runtime_error(code(epsg) + " cannot be described in a LAS file");
  return text;
}

std::vector<Eigen::Vector3d> toGrid(const std::vector<Eigen::Vector3d>& places, int epsg) { return convert(places, epsg, true); }
std::vector<Eigen::Vector3d> fromGrid(const std::vector<Eigen::Vector3d>& points, int epsg) {
  return convert(points, epsg, false);
}

}  // namespace lio_sam_offline
