#include "coordinates.hpp"

#include <proj.h>

#include <algorithm>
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

struct Axes {
  bool meters = false, feet = false, eastNorth = false;
};
Axes axesOf(PJ_CONTEXT* c, const PJ* crs) {
  const Object axes(proj_crs_get_coordinate_system(c, crs));
  std::string directions[2];
  double unit[2] = {};
  for (int i = 0; i < 2; ++i) {
    const char* direction = nullptr;
    if (!axes || !proj_cs_get_axis_info(c, axes.get(), i, nullptr, nullptr, &direction, &unit[i], nullptr, nullptr, nullptr))
      return {};
    directions[i] = direction;
  }
  Axes out;
  if (unit[0] != unit[1]) return out;
  out.meters = unit[0] == 1;
  out.feet = std::abs(unit[0] - kUsSurveyFoot) < 1e-12;  // not the international foot, 0.3048
  // Either order: convert() puts eastings first.
  out.eastNorth = (directions[0] == "east" && directions[1] == "north") || (directions[0] == "north" && directions[1] == "east");
  return out;
}

Object open(PJ_CONTEXT* c, int epsg) {
  Object crs(proj_create(c, code(epsg).c_str()));
  if (!crs) throw std::runtime_error(code(epsg) + " is not a known coordinate system");
  if (proj_get_type(crs.get()) != PJ_TYPE_PROJECTED_CRS)
    throw std::runtime_error(code(epsg) + " (" + proj_get_name(crs.get()) +
                             ") has no eastings and northings; choose a projected system, such as UTM");
  const Axes a = axesOf(c, crs.get());
  if (!a.meters && !a.feet)
    throw std::runtime_error(code(epsg) + " (" + proj_get_name(crs.get()) +
                             ") is not in meters or US survey feet; choose its version in one of those");
  if (!a.eastNorth)
    throw std::runtime_error(code(epsg) + " (" + proj_get_name(crs.get()) +
                             ") does not count east and north, so the map would come out mirrored or turned; choose another");
  return crs;
}

// Meters in one of the system's units.
double unitIn(PJ_CONTEXT* c, const PJ* crs) { return axesOf(c, crs).feet ? kUsSurveyFoot : 1; }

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
  const double unit = unitIn(c.get(), crs.get());
  std::vector<Eigen::Vector3d> out;
  for (const auto& p : in) {
    const PJ_COORD from = toGrid ? proj_coord(p.y(), p.x(), 0, 0) : proj_coord(p.x() / unit, p.y() / unit, 0, 0);
    const PJ_COORD to = proj_trans(pj.get(), toGrid ? PJ_FWD : PJ_INV, from);
    if (!std::isfinite(to.xy.x) || !std::isfinite(to.xy.y))
      throw std::runtime_error("a position cannot be converted to " + code(epsg) + ": it is outside the area it covers");
    out.push_back(toGrid ? Eigen::Vector3d(to.xy.x * unit, to.xy.y * unit, p.z()) : Eigen::Vector3d(to.xy.y, to.xy.x, p.z()));
  }
  return out;
}

}  // namespace

int utmZone(double latitude, double longitude) {
  const int zone = int(std::floor((longitude + 180) / 6)) % 60 + 1;
  return (latitude < 0 ? 32700 : 32600) + zone;
}

std::optional<SystemUnits> unitsOfSystem(const std::string& definition) {
  const Context c = quietContext();
  Object crs(proj_create(c.get(), definition.c_str()));
  if (!crs) return std::nullopt;
  if (proj_get_type(crs.get()) == PJ_TYPE_BOUND_CRS) crs.reset(proj_get_source_crs(c.get(), crs.get()));
  if (!crs) return std::nullopt;
  SystemUnits out;
  out.name = proj_get_name(crs.get());
  const auto axisUnit = [&](const PJ* one) {
    const Object cs(proj_crs_get_coordinate_system(c.get(), one));
    double factor = 1;
    if (cs) proj_cs_get_axis_info(c.get(), cs.get(), 0, nullptr, nullptr, nullptr, &factor, nullptr, nullptr, nullptr);
    return factor;
  };
  Object flat, up;
  if (proj_get_type(crs.get()) == PJ_TYPE_COMPOUND_CRS) {
    flat.reset(proj_crs_get_sub_crs(c.get(), crs.get(), 0)), up.reset(proj_crs_get_sub_crs(c.get(), crs.get(), 1));
    if (flat && proj_get_type(flat.get()) == PJ_TYPE_BOUND_CRS) flat.reset(proj_get_source_crs(c.get(), flat.get()));
    if (up && proj_get_type(up.get()) == PJ_TYPE_BOUND_CRS) up.reset(proj_get_source_crs(c.get(), up.get()));
  }
  const PJ* across = flat ? flat.get() : crs.get();
  const PJ_TYPE type = proj_get_type(across);
  out.degrees = type == PJ_TYPE_GEOGRAPHIC_2D_CRS || type == PJ_TYPE_GEOGRAPHIC_3D_CRS;
  if (out.degrees) return out;
  out.horizontal = axisUnit(across);
  out.vertical = up ? axisUnit(up.get()) : out.horizontal;
  out.verticalStated = up != nullptr;
  // A projected system may itself have three axes.
  if (const Object cs(proj_crs_get_coordinate_system(c.get(), across));
      !up && cs && proj_cs_get_axis_count(c.get(), cs.get()) > 2) {
    proj_cs_get_axis_info(c.get(), cs.get(), 2, nullptr, nullptr, nullptr, &out.vertical, nullptr, nullptr, nullptr);
    out.verticalStated = true;
  }
  return out;
}

std::string crsName(int epsg) {
  const Context c = quietContext();
  return proj_get_name(open(c.get(), epsg).get());
}

bool CoordinateSystem::covers(double latitude, double longitude) const {
  return latitude >= south && latitude <= north &&
         (west <= east ? longitude >= west && longitude <= east : longitude >= west || longitude <= east);
}

const std::vector<CoordinateSystem>& coordinateSystems() {
  static const std::vector<CoordinateSystem> all = [] {
    const Context c = quietContext();
    std::vector<CoordinateSystem> out;
    auto* want = proj_get_crs_list_parameters_create();
    const PJ_TYPE type = PJ_TYPE_PROJECTED_CRS;
    want->types = &type, want->typesCount = 1;
    int count = 0;
    auto** list = proj_get_crs_info_list_from_database(c.get(), "EPSG", want, &count);
    proj_get_crs_list_parameters_destroy(want);
    for (int i = 0; i < count; ++i) {
      const auto& s = *list[i];
      const Object crs(proj_create_from_database(c.get(), "EPSG", s.code, PJ_CATEGORY_CRS, 0, nullptr));
      const Axes a = crs ? axesOf(c.get(), crs.get()) : Axes{};
      if (!a.eastNorth || !(a.meters || a.feet) || !s.bbox_valid) continue;
      if (std::string(s.name).find("UTM grid system") != std::string::npos) continue;  // all zones in one: not a grid
      out.push_back({std::atoi(s.code), s.name, s.area_name ? s.area_name : "", a.feet, s.west_lon_degree, s.south_lat_degree,
                     s.east_lon_degree, s.north_lat_degree});
    }
    proj_crs_info_list_destroy(list);
    std::sort(out.begin(), out.end(),
              [](const auto& a, const auto& b) { return a.name != b.name ? a.name < b.name : a.epsg < b.epsg; });
    return out;
  }();
  return all;
}

double fromBox(double shown, double stored, double meters, int decimals) {
  return std::abs(shown - stored / meters) <= 0.5 * std::pow(10.0, -decimals) ? stored : shown * meters;
}

LengthUnit unitOf(Units units, int epsg) {
  bool feet = units == Units::UsSurveyFeet;
  if (units == Units::System && epsg != 0) {
    const Context c = quietContext();
    feet = unitIn(c.get(), open(c.get(), epsg).get()) != 1;
  }
  return feet ? LengthUnit{kUsSurveyFoot, "US ft", "US survey feet"} : LengthUnit{1, "m", "meters"};
}

std::string crsWkt(int epsg, Units units) {
  const Context c = quietContext();
  Object crs = open(c.get(), epsg);
  const LengthUnit own = unitOf(Units::System, epsg), wanted = unitOf(units, epsg);
  if (own.meters != wanted.meters) {  // no longer the EPSG system itself, so not under its name or code
    const bool feet = wanted.meters != 1;
    crs.reset(proj_crs_alter_cs_linear_unit(c.get(), crs.get(), feet ? "US survey foot" : "metre",  // old spelling: PROJ's name
                                            wanted.meters, "EPSG", feet ? "9003" : "9001"));
    if (crs) crs.reset(proj_alter_name(c.get(), crs.get(), (crsName(epsg) + " in " + wanted.name).c_str()));
    if (!crs) throw std::runtime_error(code(epsg) + " cannot be changed to " + wanted.name);
  }
  const char* options[] = {"MULTILINE=NO", nullptr};
  const char* text = proj_as_wkt(c.get(), crs.get(), PJ_WKT1_GDAL, options);
  // LAS asks for the first version of WKT, which has no words for some 50 rare projections.
  if (!text) text = proj_as_wkt(c.get(), crs.get(), PJ_WKT2_2019, options);
  if (!text) throw std::runtime_error(code(epsg) + " cannot be described in a LAS file");
  return text;
}

std::vector<Eigen::Vector3d> toGrid(const std::vector<Eigen::Vector3d>& places, int epsg) { return convert(places, epsg, true); }
std::vector<Eigen::Vector3d> fromGrid(const std::vector<Eigen::Vector3d>& points, int epsg) {
  return convert(points, epsg, false);
}

}  // namespace lio_sam_offline
