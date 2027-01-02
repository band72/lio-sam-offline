#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <lazperf/writers.hpp>

#include "las_file.hpp"
#include "las_read.hpp"
#include "localize_las.hpp"
#include "shell.hpp"

using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

std::string read(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), {}};
}

template <class T>
T get(const std::string& from, std::size_t at) {
  T value;
  std::memcpy(&value, from.data() + at, sizeof value);
  return value;
}

// The place of point `i` of an uncompressed file, in its own units.
std::array<double, 3> place(const std::string& file, std::size_t i) {
  const std::size_t at = get<std::uint32_t>(file, 96) + i * get<std::uint16_t>(file, 105);
  std::array<double, 3> out;
  for (int k = 0; k < 3; ++k)
    out[k] = get<std::int32_t>(file, at + 4 * k) * get<double>(file, 131 + 8 * k) + get<double>(file, 155 + 8 * k);
  return out;
}

class LocalizeLas : public ::testing::Test {
 protected:
  void SetUp() override {
    dir = fs::temp_directory_path() /
          ("localize-las-" + std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::remove_all(dir);
    fs::create_directories(dir);
  }
  void TearDown() override { fs::remove_all(dir); }
  std::string at(const char* name) const { return (dir / name).string(); }
  std::string write(const char* name, const std::string& text) const {
    std::ofstream(at(name), std::ios::binary) << text;
    return at(name);
  }
  // Points A and B of the file, and where they must be: a quarter turn, then 1000 + `east`, 2000 north, 5 up.
  void points(double east = 0) {
    source = write("now.csv", "name,x,y,z\nA,100,200,10\nB,140,200,11\n");
    const auto n = [](double v) { return std::to_string(v); };
    target = write("to.csv", "name,x,y,z\nA," + n(100 + east) + ",200,15\nB," + n(100 + east) + ",240,16\n");
  }
  const std::vector<las_file::P> three{{100, 200, 10, 2, 7}, {140, 200, 11, 7, 8}, {100, 230, 12, 6, 9}};
  fs::path dir;
  std::string source, target;
};

TEST_F(LocalizeLas, TurnsAndShiftsEveryPointAndKeepsTheRest) {
  const std::string in = write("in.las", las_file::las(three, "LOCAL_CS[\"site\",UNIT[\"metre\",1]]"));  // old spelling: WKT
  points(5);
  const LasLocalized done = localizeLas(in, source, target, at("out.las"));
  EXPECT_EQ(done.points, 3u);  // the noise too
  const std::string before = read(in), after = read(at("out.las"));
  ASSERT_EQ(after.size(), before.size());
  const std::array<std::array<double, 3>, 3> expected{{{105, 200, 15}, {105, 240, 16}, {75, 200, 17}}};
  const std::size_t start = get<std::uint32_t>(before, 96), record = get<std::uint16_t>(before, 105);
  for (std::size_t i = 0; i < 3; ++i) {
    for (int k = 0; k < 3; ++k) EXPECT_NEAR(place(after, i)[k], expected[i][k], 0.002) << i << " " << k;
    EXPECT_EQ(after.substr(start + i * record + 12, record - 12), before.substr(start + i * record + 12, record - 12)) << i;
  }
  const double bounds[] = {105, 75, 240, 200, 17, 15};  // max and min of x, y, z
  for (int k = 0; k < 6; ++k) EXPECT_NEAR(get<double>(after, 179 + 8 * k), bounds[k], 0.002) << k;
  EXPECT_NE(after.find("LOCAL_CS"), std::string::npos);  // a small move stays in the same system
  const std::string report = read(at("out.txt"));
  EXPECT_NE(report.find("turned +90.000000 degrees"), std::string::npos) << report;
  EXPECT_NE(report.find("sha256"), std::string::npos) << report;
  EXPECT_EQ(done.report, report);
}

TEST_F(LocalizeLas, ScalesOnlyWhenAskedAndThenTakesThreePoints) {
  const std::string in = write("in.las", las_file::las(three));
  source = write("now.csv", "name,x,y,z\nA,100,200,10\nB,140,200,11\nC,100,230,12\n");
  target = write("to.csv", "name,x,y,z\nA,100,200,10\nB,140.04,200,11\nC,100,230.03,12\n");
  LasLocalizeOptions o;
  o.scale = true;
  localizeLas(in, source, target, at("out.las"), o);
  EXPECT_NEAR(place(read(at("out.las")), 1)[0] - place(read(at("out.las")), 0)[0], 40.04, 0.002);
  points();
  EXPECT_THROW(localizeLas(in, source, target, at("two.las"), o), std::runtime_error);
  EXPECT_FALSE(fs::exists(at("two.las")));
}

TEST_F(LocalizeLas, ALargeMoveDropsTheSystemUnlessTheNewOneIsNamed) {
  const std::string in = write("in.las", las_file::las(three, "LOCAL_CS[\"site\",UNIT[\"metre\",1]]"));  // old spelling: WKT
  points(500000);
  const LasLocalized done = localizeLas(in, source, target, at("out.las"));
  EXPECT_EQ(read(at("out.las")).find("LOCAL_CS"), std::string::npos);
  EXPECT_NE(done.report.find("coordinate system"), std::string::npos) << done.report;
  EXPECT_NEAR(place(read(at("out.las")), 0)[0], 500100, 0.002);
  LasLocalizeOptions o;
  o.epsg = 32617;
  localizeLas(in, source, target, at("named.las"), o);
  EXPECT_NE(lasFrame(at("named.las")).system.find("UTM zone 17N"), std::string::npos) << lasFrame(at("named.las")).system;
}

TEST_F(LocalizeLas, WritesACompressedFileAsLas) {
  {
    lazperf::writer::named_file::config config({0.001, 0.001, 0.001}, {0, 0, 0}, 2);  // two chunks
    config.pdrf = 3, config.minor_version = 2;
    lazperf::writer::named_file file(at("in.laz"), config);
    for (const auto& p : three) {
      std::string record(34, '\0');
      const double v[3] = {p.x, p.y, p.z};
      for (int k = 0; k < 3; ++k) las_file::put<std::int32_t>(record, 4 * k, std::int32_t(std::llround(v[k] / 0.001)));
      record[15] = char(p.cls);
      file.writePoint(record.data());
    }
    file.close();
  }
  points(5);
  EXPECT_EQ(localizeLas(at("in.laz"), source, target, at("out.las")).points, 3u);
  const std::string after = read(at("out.las"));
  EXPECT_EQ(static_cast<unsigned char>(after[104]), 3);  // no longer marked as compressed
  EXPECT_EQ(after.find("laszip"), std::string::npos);
  EXPECT_NEAR(place(after, 2)[0], 75, 0.002);
  EXPECT_EQ(openLas(at("out.las")).cloud->size(), 2u);  // noise left out on opening, as before
}

TEST_F(LocalizeLas, ReadsThePointsInTheFilesUnits) {
  // GeoTIFF keys: projected, and in US survey feet.
  const std::string in = write("in.las", las_file::las(three, {{1024, 1}, {3076, 9003}, {4099, 9003}}));
  points(5);
  const LasLocalized done = localizeLas(in, source, target, at("out.las"));
  EXPECT_NEAR(place(read(at("out.las")), 0)[0], 105, 0.002);
  EXPECT_NEAR(place(read(at("out.las")), 0)[2], 15, 0.002);
  EXPECT_NE(done.report.find("US ft"), std::string::npos) << done.report;
}

TEST_F(LocalizeLas, KeepsTheRecordsAfterThePointsInLas14) {
  // LAS 1.4, point format 6, with the system and one other record after the points.
  constexpr std::size_t kHeader = 375, kPoint = 30;
  std::string file(kHeader + kPoint * three.size(), '\0');
  file.replace(0, 4, "LASF");
  file[24] = 1, file[25] = 4, file[104] = 6;
  las_file::put<std::uint16_t>(file, 94, kHeader);
  las_file::put<std::uint32_t>(file, 96, kHeader);
  las_file::put<std::uint16_t>(file, 105, kPoint);
  for (int k = 0; k < 3; ++k) las_file::put(file, 131 + 8 * k, 0.001);
  las_file::put<std::uint64_t>(file, 247, three.size());
  for (std::size_t i = 0; i < three.size(); ++i) {
    const double v[3] = {three[i].x, three[i].y, three[i].z};
    for (int k = 0; k < 3; ++k)
      las_file::put<std::int32_t>(file, kHeader + kPoint * i + 4 * k, std::int32_t(std::llround(v[k] / 0.001)));
  }
  las_file::put<std::uint64_t>(file, 235, file.size());
  las_file::put<std::uint32_t>(file, 243, 2);
  const auto record = [](const char* user, std::uint16_t id, const std::string& data) {
    std::string out(60, '\0');
    out.replace(2, std::strlen(user), user);
    las_file::put<std::uint16_t>(out, 18, id);
    las_file::put<std::uint64_t>(out, 20, data.size());
    return out + data;
  };
  const std::string other = record("mine", 7, "keep me");
  file += record("LASF_Projection", 2112, "LOCAL_CS[\"site\",UNIT[\"metre\",1]]") + other;  // old spelling: WKT
  const std::string in = write("in.las", file);
  points(500000);
  localizeLas(in, source, target, at("out.las"));
  const std::string after = read(at("out.las"));
  EXPECT_EQ(after.find("LOCAL_CS"), std::string::npos);
  EXPECT_EQ(get<std::uint32_t>(after, 243), 1u);
  const auto start = std::size_t(get<std::uint64_t>(after, 235));
  ASSERT_EQ(after.size(), start + other.size());
  EXPECT_EQ(after.substr(start), other);
  EXPECT_NEAR(place(after, 0)[0], 500100, 0.002);
}

TEST_F(LocalizeLas, RefusesToOverwriteItsInputOrWriteAnythingButLas) {
  const std::string in = write("in.las", las_file::las(three));
  points(5);
  EXPECT_THROW(localizeLas(in, source, target, in), std::runtime_error);
  EXPECT_THROW(localizeLas(in, source, target, at("out.laz")), std::runtime_error);
  EXPECT_EQ(read(in), las_file::las(three));
}

TEST_F(LocalizeLas, RunsFromTheCommandLine) {
  const std::string in = write("in.las", las_file::las(three));
  points(5);
  const std::string command = std::string("\"") + LIO_SAM_PROGRAM + "\" localize-las \"" + in + "\" --control \"" + target +
                              "\" --source \"" + source + "\" --out \"" + at("out.las") + "\" > \"" + at("log") + "\"";
  EXPECT_EQ(test_shell::run(command), 0);
  EXPECT_NE(read(at("log")).find("turned +90"), std::string::npos) << read(at("log"));
}

}  // namespace
