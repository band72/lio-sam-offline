#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <lazperf/writers.hpp>
#include <random>

#include "../src/platform.hpp"
#include "las_file.hpp"
#include "lio_sam_offline/las.hpp"
#include "las_read.hpp"

using namespace lio_sam_offline;
using las_file::las;
using las_file::P;
using las_file::put;

namespace {

namespace fs = std::filesystem;

std::string temporary(const std::string& name) {
  return (fs::temp_directory_path() / (std::to_string(lio_sam_offline::platform::processId()) + "_" + name)).string();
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

// A LAZ file of `count` points in chunks of 7, format 3 (LAS 1.2) or 6 (LAS 1.4), as its bytes.
std::string lazBytes(int format, int count) {
  const auto path = temporary("made.laz");
  {
    lazperf::writer::named_file::config config({0.001, 0.001, 0.001}, {0, 0, 0}, 7);
    config.pdrf = format, config.minor_version = format >= 6 ? 4 : 2;
    lazperf::writer::named_file file(path, config);
    for (int i = 0; i < count; ++i) {
      std::string record(format >= 6 ? 30 : 34, '\0');
      put<std::int32_t>(record, 0, 1000 * i), put<std::int32_t>(record, 4, 37 * i * i), put<std::int32_t>(record, 8, 11 * i);
      put<std::uint16_t>(record, 12, std::uint16_t(i * 97));
      record[14] = 0x11;
      file.writePoint(record.data());
    }
    file.close();
  }
  std::ifstream in(path, std::ios::binary);
  std::string out((std::istreambuf_iterator<char>(in)), {});
  in.close();  // Windows does not remove an open file
  fs::remove(path);
  return out;
}

std::uint32_t wordAt(const std::string& bytes, std::size_t at) {
  std::uint32_t out;
  std::memcpy(&out, &bytes[at], sizeof out);
  return out;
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
  EXPECT_EQ(map.units, Units::Meters);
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
  // In meters inside, and the same place.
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
  EXPECT_NE(map.las->note.find("meters"), std::string::npos);  // it states no coordinate system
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

TEST(LasRead, ShowsInternationalFeetAsMetersAndSaysSo) {
  const auto path =
      written("intl.las", las({{1000, 1000, 10}},
                              "PROJCS[\"feet\",GEOGCS[\"g\",DATUM[\"d\",SPHEROID[\"s\",6378137,298.257]],PRIMEM[\"Greenwich\",0],"
                              "UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],"
                              "PARAMETER[\"central_meridian\",-81],UNIT[\"foot\",0.3048]]"));
  const Map map = openLas(path);
  EXPECT_EQ(map.units, Units::Meters);
  EXPECT_NEAR(full(map, 0).x(), 304.8, 0.002);
  EXPECT_NE(map.las->note.find("meters"), std::string::npos) << map.las->note;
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

TEST(LasRead, RefusesCompressedFormatsItCannotRead) {
  std::string bytes = lazBytes(3, 20);
  bytes[104] = char(0x80 | 5);  // with wave packets
  put<std::uint16_t>(bytes, 105, 63);
  const auto path = written("waves.laz", bytes);
  EXPECT_NE(whyNot(path).find("point format 5"), std::string::npos) << whyNot(path);
  fs::remove(path);
}

TEST(LasRead, SurvivesAWrongChunkTable) {
  for (const int format : {3, 6}) {
    const std::string whole = lazBytes(format, 40);
    const auto table = std::size_t(wordAt(whole, wordAt(whole, 96)));
    for (const std::uint32_t count : {1u, 0xFFFFFFFFu}) {
      std::string bytes = whole;
      put(bytes, table + 4, count);
      const auto path = written("chunks.laz", bytes);
      EXPECT_FALSE(whyNot(path).empty()) << format << " " << count;
      fs::remove(path);
    }
  }
}

// Whatever a damaged file says, the program must not fall over: it opens it, or says why not.
TEST(LasRead, SurvivesDamagedCompressedFiles) {
  std::mt19937 random(7);
  for (const int format : {3, 6}) {
    const std::string whole = lazBytes(format, 100);
    const auto at = std::size_t(wordAt(whole, 96));
    for (int i = 0; i < 600; ++i) {
      std::string bytes = whole;
      if (i < 100)
        bytes.resize(at + random() % (bytes.size() - at));  // cut short
      else
        for (int k = 0; k <= i % 3; ++k) bytes[at + random() % (bytes.size() - at)] = char(random());
      const auto path = written("damaged.laz", bytes);
      whyNot(path);
      fs::remove(path);
    }
  }
}

TEST(LasRead, TakesTheHeightUnitFromTheVerticalSystem) {
  // Horizontal in US survey feet, heights in meters (NAVD88), and the other way round.
  auto path = written("mixed.las", las_file::las({{1000, 1000, 10}}, {{1024, 1}, {3072, 2236}, {4096, 5703}}));
  Map map = openLas(path);
  EXPECT_NEAR(full(map, 0).z(), 10, 0.001);
  EXPECT_EQ(map.units, Units::UsSurveyFeet);
  EXPECT_NE(map.las->note.find("Heights in the file are in meters"), std::string::npos) << map.las->note;
  path = written("mixed.las", las_file::las({{1000, 1000, 10}}, {{1024, 1}, {3072, 26917}, {4096, 6360}}));
  map = openLas(path);
  EXPECT_NEAR(full(map, 0).z(), 10 * 1200.0 / 3937, 0.001);
  EXPECT_NE(map.las->note.find("Heights in the file are in US survey feet"), std::string::npos) << map.las->note;
  fs::remove(path);
}

TEST(LasRead, KeepsPrecisionWhereTheHeaderBoundsAreWrong) {
  std::string bytes = las({{2000000.123, 1500000.223, 1}, {2000000.323, 1500000.423, 1}});
  put<double>(bytes, 187, 0.0), put<double>(bytes, 203, 0.0);  // the minimum of x and y
  const auto path = written("bounds.las", bytes);
  const Map map = openLas(path);
  EXPECT_LT((full(map, 0) - Eigen::Vector3d(2000000.123, 1500000.223, 1)).norm(), 0.002);
  EXPECT_LT((full(map, 1) - Eigen::Vector3d(2000000.323, 1500000.423, 1)).norm(), 0.002);
  fs::remove(path);
}

TEST(LasRead, StreamsEveryPointButNoiseInMeters) {
  const std::string feet =
      "PROJCS[\"feet\",GEOGCS[\"g\",DATUM[\"d\",SPHEROID[\"s\",6378137,298.257]],PRIMEM[\"Greenwich\",0],"
      "UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],PARAMETER[\"central_meridian\",-81],"
      "UNIT[\"US survey foot\",0.304800609601219]]";
  const auto path = written("stream.las", las({{1000, 2000, 10, 2}, {1001, 2000, 50, 7}, {1002, 2000, 12, 6}}, feet));
  constexpr double foot = 1200.0 / 3937;
  EXPECT_NEAR(lasFrame(path).horizontal, foot, 1e-9);
  EXPECT_NEAR(lasFrame(path).vertical, foot, 1e-9);
  std::vector<Eigen::Vector3d> at;
  std::vector<int> classes;
  forEachLasPoint(path, [&](const Eigen::Vector3d& p, std::uint8_t cls) { at.push_back(p), classes.push_back(cls); });
  ASSERT_EQ(at.size(), 2u);
  EXPECT_LT((at[1] - Eigen::Vector3d(1002, 2000, 12) * foot).norm(), 0.001);
  EXPECT_EQ(classes, (std::vector<int>{2, 6}));
  EXPECT_THROW(forEachLasPoint("/nowhere.las", [](const Eigen::Vector3d&, std::uint8_t) {}), std::runtime_error);
  fs::remove(path);
}
