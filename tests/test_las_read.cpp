#include <gtest/gtest.h>
#include <unistd.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <lazperf/writers.hpp>

#include "lio_sam_offline/las.hpp"
#include "lio_sam_offline/las_read.hpp"

using namespace lio_sam_offline;

namespace {

namespace fs = std::filesystem;

std::string temporary(const std::string& name) {
  return (fs::temp_directory_path() / (std::to_string(getpid()) + "_" + name)).string();
}

template <class T>
void put(std::string& to, std::size_t at, T value) {
  std::memcpy(&to[at], &value, sizeof value);
}

struct P {
  double x, y, z;
  std::uint8_t cls = 0;
  std::uint16_t red = 0;
};

// LAS 1.2, point format 2 (with colour), with a WKT record if `wkt` is given.
std::string las(const std::vector<P>& points, const std::string& wkt = "") {
  constexpr std::size_t kHeader = 227, kPoint = 26;
  const std::size_t vlr = wkt.empty() ? 0 : 54 + wkt.size() + 1;
  std::string out(kHeader + vlr + kPoint * points.size(), '\0');
  out.replace(0, 4, "LASF");
  out[24] = 1, out[25] = 2;
  put<std::uint16_t>(out, 94, kHeader);
  put<std::uint32_t>(out, 96, std::uint32_t(kHeader + vlr));
  put<std::uint32_t>(out, 100, wkt.empty() ? 0 : 1);
  out[104] = 2;
  put<std::uint16_t>(out, 105, kPoint);
  put<std::uint32_t>(out, 107, std::uint32_t(points.size()));
  for (int k = 0; k < 3; ++k) put(out, 131 + 8 * k, 0.001), put(out, 155 + 8 * k, 0.0);
  double low[3] = {1e300, 1e300, 1e300}, high[3] = {-1e300, -1e300, -1e300};
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double v[3] = {points[i].x, points[i].y, points[i].z};
    const std::size_t at = kHeader + vlr + kPoint * i;
    for (int k = 0; k < 3; ++k) {
      put<std::int32_t>(out, at + 4 * k, std::int32_t(std::llround(v[k] / 0.001)));
      low[k] = std::min(low[k], v[k]), high[k] = std::max(high[k], v[k]);
    }
    put<std::uint16_t>(out, at + 12, std::uint16_t(100 + i));
    out[at + 15] = char(points[i].cls);
    put<std::uint16_t>(out, at + 20, points[i].red);
  }
  for (int k = 0; k < 3; ++k) put(out, 179 + 16 * k, high[k]), put(out, 187 + 16 * k, low[k]);
  if (!wkt.empty()) {
    out.replace(kHeader + 2, 15, "LASF_Projection");
    put<std::uint16_t>(out, kHeader + 18, 2112);
    put<std::uint16_t>(out, kHeader + 20, std::uint16_t(wkt.size() + 1));
    out.replace(kHeader + 54, wkt.size(), wkt);
  }
  return out;
}

std::string written(const std::string& name, const std::string& bytes) {
  const auto path = temporary(name);
  std::ofstream(path, std::ios::binary) << bytes;
  return path;
}

Eigen::Vector3d full(const Map& map, std::size_t i) {
  const auto& p = (*map.cloud)[i];
  return Eigen::Vector3d(p.x, p.y, p.z) + *map.origin;
}

Map sample() {
  Map map;
  map.cloud.reset(new MapCloud);
  for (int i = 0; i < 10; ++i) {
    pcl::PointXYZI p;
    p.x = float(i), p.y = float(2 * i), p.z = 1.5f, p.intensity = float(10 * i);
    map.cloud->push_back(p);
  }
  map.origin = Eigen::Vector3d(436500, 3352200, 0);
  map.epsg = 32617;
  return map;
}

std::string whyNot(const std::string& path) {
  try {
    openLas(path);
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(LasRead, ReadsWhatTheProgramWrites) {
  const auto path = temporary("own.las");
  exportLas(sample(), path);
  const Map map = openLas(path);
  ASSERT_TRUE(map.las && map.origin && map.cloud);
  ASSERT_EQ(map.cloud->size(), 10u);
  EXPECT_LT((full(map, 3) - Eigen::Vector3d(436503, 3352206, 1.5)).norm(), 0.002);
  EXPECT_EQ((*map.cloud)[3].intensity, 30);
  EXPECT_EQ(map.units, Units::Metres);
  EXPECT_NE(map.las->system.find("UTM zone 17N"), std::string::npos) << map.las->system;
  EXPECT_TRUE(map.las->note.empty()) << map.las->note;
  EXPECT_TRUE(map.las->classes.empty() && map.las->colors.empty());
  EXPECT_TRUE(map.trajectory.empty());
  fs::remove(path);
}

TEST(LasRead, KeepsUsSurveyFeetAsTheUnit) {
  Map feet = sample();
  feet.epsg = 6438;  // NAD83(2011) / Florida East (ftUS)
  const auto path = temporary("feet.las");
  exportLas(feet, path);
  const Map map = openLas(path);
  EXPECT_EQ(map.units, Units::UsSurveyFeet);
  // In metres inside, and the same place.
  EXPECT_LT((full(map, 3) - Eigen::Vector3d(436503, 3352206, 1.5)).norm(), 0.002);
  fs::remove(path);
}

TEST(LasRead, ReadsCompressedFiles) {
  const auto path = temporary("small.laz");
  {
    lazperf::writer::named_file::config config({0.001, 0.001, 0.001}, {1000, 2000, 0}, 7);  // several chunks
    config.pdrf = 6, config.minor_version = 4;
    lazperf::writer::named_file file(path, config);
    for (int i = 0; i < 20; ++i) {
      std::string record(30, '\0');
      put<std::int32_t>(record, 0, 1000 * i), put<std::int32_t>(record, 4, 500 * i), put<std::int32_t>(record, 8, 2500);
      put<std::uint16_t>(record, 12, std::uint16_t(i));
      record[14] = 0x11, record[16] = 6;
      file.writePoint(record.data());
    }
    file.close();
  }
  const Map map = openLas(path);
  ASSERT_EQ(map.cloud->size(), 20u);
  EXPECT_LT((full(map, 13) - Eigen::Vector3d(1013, 2006.5, 2.5)).norm(), 0.002);
  EXPECT_EQ((*map.cloud)[13].intensity, 13);
  ASSERT_EQ(map.las->classes.size(), 20u);
  EXPECT_EQ(map.las->classes[13], 6);
  EXPECT_NE(map.las->note.find("metres"), std::string::npos);  // it states no coordinate system
  fs::remove(path);
}

TEST(LasRead, ThinsALargeFileEvenly) {
  std::vector<P> points;
  for (int i = 0; i < 100; ++i) points.push_back({double(i), 0, 0});
  const auto path = written("many.las", las(points));
  const Map map = openLas(path, 30);
  EXPECT_EQ(map.las->total, 100u);
  EXPECT_EQ(map.las->every, 4u);
  ASSERT_EQ(map.cloud->size(), 25u);
  EXPECT_NEAR(full(map, 24).x(), 96, 0.002);
  fs::remove(path);
}

TEST(LasRead, LeavesOutNoiseAndSaysHowMuch) {
  const auto path = written("noise.las", las({{1, 1, 1, 2, 65535}, {2, 2, -90, 7}, {3, 3, 90, 18}, {4, 4, 2, 6}}));
  const Map map = openLas(path);
  EXPECT_EQ(map.cloud->size(), 2u);
  EXPECT_EQ(map.las->noise, 2u);
  EXPECT_EQ(map.las->classes, (std::vector<std::uint8_t>{2, 6}));
  ASSERT_EQ(map.las->colors.size(), 2u);
  EXPECT_EQ(map.las->colors[0][0], 255);  // 16 bits in the file
  fs::remove(path);
}

TEST(LasRead, ShowsInternationalFeetAsMetresAndSaysSo) {
  const auto path =
      written("intl.las", las({{1000, 1000, 10}},
                              "PROJCS[\"feet\",GEOGCS[\"g\",DATUM[\"d\",SPHEROID[\"s\",6378137,298.257]],PRIMEM[\"Greenwich\",0],"
                              "UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],"
                              "PARAMETER[\"central_meridian\",-81],UNIT[\"foot\",0.3048]]"));
  const Map map = openLas(path);
  EXPECT_EQ(map.units, Units::Metres);
  EXPECT_NEAR(full(map, 0).x(), 304.8, 0.002);
  EXPECT_NE(map.las->note.find("metres"), std::string::npos) << map.las->note;
  fs::remove(path);
}

TEST(LasRead, RefusesLongitudeAndLatitude) {
  const auto path = written("degrees.las", las({{-81, 30, 10}},
                                               "GEOGCS[\"WGS 84\",DATUM[\"WGS_1984\",SPHEROID[\"WGS 84\",6378137,298.257223563]],"
                                               "PRIMEM[\"Greenwich\",0],UNIT[\"degree\",0.0174532925199433]]"));
  EXPECT_NE(whyNot(path).find("longitude"), std::string::npos) << whyNot(path);
  fs::remove(path);
}

TEST(LasRead, SaysWhatIsWrongWithABrokenFile) {
  std::vector<P> points(50, P{1, 1, 1});
  const auto whole = las(points);
  for (const auto& [name, bytes] : {std::pair{std::string("empty.las"), std::string()},
                                    {"text.las", "not a point cloud at all"},
                                    {"short.las", whole.substr(0, whole.size() - 100)},
                                    {"none.las", las({})},
                                    {"cut.laz", whole.substr(0, 300)}}) {
    const auto path = written(name, bytes);
    EXPECT_FALSE(whyNot(path).empty()) << name;
    fs::remove(path);
  }
  EXPECT_FALSE(whyNot("/nowhere/at.las").empty());
}
