#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "drive.hpp"
#include "track_file.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;
namespace fs = std::filesystem;

namespace {
constexpr double kDegree = M_PI / 180;

struct TrackFile : ::testing::Test {
  fs::path dir = fs::temp_directory_path() /
                 ("lio-sam-tracks-" + std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()));
  TrackFile() { fs::remove_all(dir), fs::create_directories(dir); }
  ~TrackFile() override { fs::remove_all(dir); }
  std::string at(const std::string& name) const { return (dir / name).string(); }
  std::string write(const std::string& name, const std::string& text) const {
    std::ofstream(at(name), std::ios::binary) << text;
    return at(name);
  }
  std::string read(const std::string& name) const {
    std::ifstream in(at(name), std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
  }
};

Track shortTrack() {
  Track t = driveTrack(1);
  t.points.resize(40);
  return t;
}
void expectSame(const Track& a, const Track& b, double meters, double radians) {
  ASSERT_EQ(a.points.size(), b.points.size());
  for (std::size_t i = 0; i < a.points.size(); ++i) {
    ASSERT_NEAR(a.points[i].time, b.points[i].time, 2e-6) << i;
    ASSERT_LT((a.points[i].position - b.points[i].position).norm(), meters) << i;
    Vector3d turn = a.points[i].rollPitchYaw - b.points[i].rollPitchYaw;
    turn.z() = std::remainder(turn.z(), 2 * M_PI);
    ASSERT_LT(turn.norm(), radians) << i;
  }
}
}  // namespace

TEST_F(TrackFile, SbetComesBackTheSame) {
  Track t = shortTrack();
  for (auto& p : t.points) p.sigma = {0.01, 0.02, 0.03}, p.attitudeSigma = {0.001, 0.002, 0.003};
  EXPECT_EQ(writeTrack(t, at("a.sbet")), (std::vector<std::string>{at("a.sbet"), at("a.smrmsg")}));
  EXPECT_EQ(fs::file_size(at("a.sbet")), 40u * 136);
  EXPECT_EQ(fs::file_size(at("a.smrmsg")), 40u * 80);
  Track back = readTrack(at("a.sbet"));
  EXPECT_EQ(back.clock, Clock::GpsWeek);
  EXPECT_NEAR(back.points[0].time, gpsWeekSeconds(t.points[0].time), 1e-6);
  useUnixTime(back, kDriveStart + 1e5);
  expectSame(inGrid(back, kDriveSystem), t, 1e-4, 1e-7);
  EXPECT_LT((back.points[3].sigma - t.points[3].sigma).norm(), 1e-12);
  EXPECT_LT((back.points[3].attitudeSigma - t.points[3].attitudeSigma).norm(), 1e-12);
}
TEST_F(TrackFile, SbetCountsAsApplanixDoes) {
  // Heading east and climbing at 5 m/s, right side down.
  Track t;
  t.frame = Track::Places, t.attitude = true;
  t.points.resize(3);
  for (int i = 0; i < 3; ++i) {
    t.points[i].time = kDriveStart + i;
    t.points[i].position = {48, 11 + i * 5 / (111320 * std::cos(48 * kDegree)), 500.0 + i};
    t.points[i].rollPitchYaw = {0.1, -0.2, 0};  // map axes: a positive pitch points down
  }
  writeTrack(t, at("a.sbet"));
  double r[17];
  std::ifstream in(at("a.sbet"), std::ios::binary);
  in.seekg(136);
  in.read(reinterpret_cast<char*>(r), sizeof r);
  EXPECT_NEAR(r[1], 48 * kDegree, 1e-12);
  EXPECT_NEAR(r[4], 0, 1e-6);     // north
  EXPECT_NEAR(r[5], -5, 0.02);    // west
  EXPECT_NEAR(r[6], 1, 1e-9);     // up
  EXPECT_NEAR(r[7], 0.1, 1e-12);  // right side down
  EXPECT_NEAR(r[8], 0.2, 1e-12);  // nose up
  EXPECT_NEAR(r[9], M_PI / 2, 1e-12);
  EXPECT_EQ(r[10], 0);
}
TEST_F(TrackFile, SbetHeadingsLoseTheWanderAngle) {
  // The course over ground between two records of a real file (pos-rs, data/2-points.sbet), whose heading is that of an aircraft.
  const double records[2][17] = {{151631.0028, 0.5, -1.5, 100, 0, 0, 0, 0, 0, 3.046773, -0.021984},
                                 {151631.0078, 0.5, -1.5, 100, 0, 0, 0, 0, 0, 3.046773, -0.021984}};
  std::ofstream(at("a.out"), std::ios::binary).write(reinterpret_cast<const char*>(records), sizeof records);
  const Track t = readTrack(at("a.out"));
  EXPECT_NEAR(std::remainder(M_PI / 2 - t.points[0].rollPitchYaw.z() - (3.046773 + 0.021984), 2 * M_PI), 0, 1e-12);
  EXPECT_FALSE(t.points[0].sigma.any());
}
TEST_F(TrackFile, ReadsRtklib) {
  const std::string head = "% program   : RTKPOST ver.2.4.3\r\n% ref pos   : 48.1  11.5  540.0\r\n%\r\n";
  const auto gps = readTrack(write(
      "a.pos",
      head +
          "%  GPST                  latitude(deg) longitude(deg)  height(m)   Q  ns   sdn(m)   sde(m)   sdu(m)  sdne(m)  sdeu(m)  sdun(m) age(s)  ratio\r\n"
          "2020/09/13 12:26:58.000   48.100000000   11.500000000   540.1234   1  12   0.0100   0.0080   0.0200   0.0010   0.0010   0.0010   1.00   50.0\r\n"
          "2020/09/13 12:26:58.200   48.100001000   11.500002000   540.2234   2  12   0.1100   0.1080   0.2200   0.0010   0.0010   0.0010   1.00    1.0\r\n"));
  ASSERT_EQ(gps.points.size(), 2u);
  EXPECT_NEAR(gps.points[0].time, kDriveStart, 1e-6);  // 18 leap seconds
  EXPECT_NEAR(gps.points[1].time, kDriveStart + 0.2, 1e-6);
  EXPECT_LT((gps.points[0].position - Vector3d(48.1, 11.5, 540.1234)).norm(), 1e-12);
  EXPECT_LT((gps.points[0].sigma - Vector3d(0.008, 0.01, 0.02)).norm(), 1e-12);  // east first
  EXPECT_EQ(gps.points[1].quality, 2);
  EXPECT_FALSE(gps.attitude);
  const auto week = readTrack(write(
      "b.pos",
      head + "%  GPST          latitude(deg) longitude(deg)  height(m)   Q  ns\n2123  44818.000   48.1   11.5   540.1  1  9\n"));
  EXPECT_NEAR(week.points[0].time, kDriveStart, 1e-6);
  const auto utc = readTrack(write(
      "c.pos",
      head +
          "%  UTC                   latitude(deg) longitude(deg)  height(m)   Q  ns\n2020/09/13 12:26:40.0   48.1   11.5   540.1  1  9\n"));
  EXPECT_NEAR(utc.points[0].time, kDriveStart, 1e-6);
  EXPECT_THROW(
      readTrack(write("d.pos", head + "%  GPST   x-ecef(m)   y-ecef(m)   z-ecef(m)   Q  ns\n2123  44818.000   1 2 3  1  9\n")),
      std::runtime_error);
}
TEST_F(TrackFile, ReadsNmea) {
  const auto line = [](const std::string& body) {
    unsigned sum = 0;
    for (const char c : body) sum ^= static_cast<unsigned char>(c);
    char end[8];
    std::snprintf(end, sizeof end, "*%02X\r\n", sum);
    return "$" + body + end;
  };
  const std::string log = line("GNGGA,235959.50,4806.0000,N,01130.0000,W,4,12,0.6,500.0,M,47.0,M,1.0,0000") +
                          line("GNGST,235959.50,0.1,,,,0.011,0.012,0.023") +
                          line("GNGGA,000000.50,4806.0600,N,01130.0000,W,5,12,0.6,501.0,M,47.0,M,1.0,0000") +
                          line("GNRMC,000000.50,A,4806.0600,N,01130.0000,W,0.1,,140920,,,A") +
                          "$GNGGA,000001.50,4806.0600,N,01130.0000,W,5,12,0.6,501.0,M,47.0,M,1.0,0000*00\r\n" +  // damaged
                          line("GNGGA,000002.50,4806.0600,N,01130.0000,W,0,0,,,M,,M,,");                         // no fix
  const Track t = readTrack(write("a.nmea", log));
  ASSERT_EQ(t.points.size(), 2u);
  const double midnight = kDriveStart - 44800 + 86400;  // to 2020-09-14
  EXPECT_NEAR(t.points[0].time, midnight - 0.5, 1e-6);
  EXPECT_NEAR(t.points[1].time, midnight + 0.5, 1e-6);
  EXPECT_LT((t.points[0].position - Vector3d(48.1, -11.5, 547)).norm(), 1e-9);
  EXPECT_NEAR(t.points[1].position.x(), 48.101, 1e-9);
  EXPECT_LT((t.points[0].sigma - Vector3d(0.012, 0.011, 0.023)).norm(), 1e-12);
  EXPECT_EQ(t.points[0].quality, 1);
  EXPECT_EQ(t.points[1].quality, 2);
  ASSERT_EQ(t.notes.size(), 1u);
  EXPECT_THROW(readTrack(write("b.nmea", line("GNGGA,000000.50,4806.0600,N,01130.0000,W,5,12,0.6,501.0,M,47.0,M,1.0,0000"))),
               std::runtime_error);
}
TEST_F(TrackFile, OurTablesComeBackTheSame) {
  const Track t = shortTrack();
  writeTrack(t, at("a.csv"));
  expectSame(readTrack(at("a.csv"), {kDriveSystem, Units::System, {}, ""}), t, 2e-4, 2e-6);
  // Without being told the system: from the latitudes, with the headings turned back to true north.
  Track places = readTrack(at("a.csv"));
  EXPECT_EQ(places.frame, Track::Places);
  expectSame(inGrid(places, kDriveSystem), t, 2e-4, 1e-4);
  writeTrack(t, at("feet.csv"), Units::UsSurveyFeet);
  places = readTrack(at("feet.csv"));
  EXPECT_EQ(places.notes.size(), 2u);
  expectSame(inGrid(places, kDriveSystem), t, 2e-4, 1e-4);
}
TEST_F(TrackFile, ReadsTablesOfOtherPrograms) {
  const Track t = readTrack(write(
      "a.txt",
      "GPS Week;GPSTime (s);Latitude (deg);Longitude (deg);Ellipsoidal Height (m);Roll (deg);Pitch (deg);Heading (deg);SD East (m);SD North (m);SD Up (m);Q\n"
      "2123;44818.0;48.1;11.5;540.5;1;2;90;0.01;0.02;0.03;1\n"));
  ASSERT_EQ(t.points.size(), 1u);
  EXPECT_NEAR(t.points[0].time, kDriveStart, 1e-6);
  EXPECT_LT((t.points[0].position - Vector3d(48.1, 11.5, 540.5)).norm(), 1e-12);
  EXPECT_LT((t.points[0].rollPitchYaw - Vector3d(1, -2, 0) * kDegree).norm(), 1e-12);
  EXPECT_LT((t.points[0].sigma - Vector3d(0.01, 0.02, 0.03)).norm(), 1e-12);
  EXPECT_EQ(t.points[0].quality, 1);
  const Track grid =
      readTrack(write("b.txt", "# exported by something\n#time easting northing height\n44818 100 200 30\n44819 101 200 30\n"));
  EXPECT_EQ(grid.frame, Track::Local);
  EXPECT_EQ(grid.clock, Clock::GpsWeek);
  EXPECT_FALSE(grid.attitude);
  EXPECT_EQ(grid.points[1].position.x(), 101);
  for (const char* bad :
       {"time,x,y\n1,2,3\n", "a,b,c\n1,2,3\n", "time,x,y,z\n1,2,oops,4\n", "1,2,3\n", "time,x,y,z\n", "time,x,y,z\n1,2\n", ""})
    EXPECT_THROW(readTrack(write("bad.csv", bad)), std::runtime_error) << bad;
}
TEST_F(TrackFile, DecimalCommas) {
  for (const std::string separator : {";", "\t"}) {
    std::string text = "time;x;y;z\n1700000000,5;500000,25;4649776,50;210,75\n";
    for (auto at = text.find(';'); at != std::string::npos; at = text.find(';', at + 1)) text.replace(at, 1, separator);
    const Track t = readTrack(write("a.txt", text));
    EXPECT_NEAR(t.points[0].time, 1700000000.5, 1e-6);
    EXPECT_LT((t.points[0].position - Vector3d(500000.25, 4649776.5, 210.75)).norm(), 1e-9);
  }
  // Between cells that are separated by commas too, nobody can tell which is which.
  EXPECT_THROW(readTrack(write("b.csv", "time,x,y,z\n1700000000,5,500000,25,4649776,50,210,75\n")), std::runtime_error);
  EXPECT_NO_THROW(readTrack(write("c.csv", "time,x,y,z\n1700000000,1,2,3,\n")));  // a comma at the end is common
}
TEST_F(TrackFile, HeightsWithLatitudesAreInMeters) {
  constexpr int kFlorida = 2236;  // in US survey feet
  const std::string text = "time,latitude,longitude,height,sd_x,sd_y,sd_z\n1700000000,26.7,-80.2,100,1,2,3\n";
  const TrackFileOptions feet{kFlorida, Units::System, {}, ""};
  const Track t = readTrack(write("a.csv", text), feet);
  EXPECT_EQ(t.frame, Track::Places);
  EXPECT_NEAR(t.points[0].position.z(), 100, 1e-9);
  EXPECT_LT((t.points[0].sigma - Vector3d(1, 2, 3)).norm(), 1e-9);
  // Unless the file or the user says otherwise.
  EXPECT_NEAR(readTrack(at("a.csv"), {0, Units::UsSurveyFeet, {}, ""}).points[0].position.z(), 100 * kUsSurveyFoot, 1e-9);
  const auto named = readTrack(write("b.csv", "time,latitude,longitude,height (ft)\n1700000000,26.7,-80.2,100\n"));
  EXPECT_NEAR(named.points[0].position.z(), 100 * kUsSurveyFoot, 1e-9);
}
TEST_F(TrackFile, OurTablesInFeetWithoutAttitude) {
  Track t = shortTrack();
  t.attitude = false;
  for (auto& p : t.points) p.rollPitchYaw.setZero();
  writeTrack(t, at("feet.csv"), Units::UsSurveyFeet);
  expectSame(inGrid(readTrack(at("feet.csv")), kDriveSystem), t, 2e-4, 1e-4);
}
TEST_F(TrackFile, TablesGoIntoAnotherSystem) {
  const Track t = shortTrack();
  writeTrack(t, at("a.csv"));
  const Track other = readTrack(at("a.csv"), {31468, Units::System, {}, ""});  // Gauss-Krüger, of the same area
  EXPECT_EQ(other.frame, Track::Places);
  expectSame(inGrid(inGrid(other, 31468), kDriveSystem), t, 2e-4, 1e-4);
}
TEST_F(TrackFile, HeadingsCountFromTrueNorth) {
  Track t = shortTrack();
  const Track places = asPlaces(t);
  std::string text = "time,x,y,z,roll (rad),pitch (rad),heading (rad)\n";
  for (std::size_t i = 0; i < t.points.size(); ++i) {
    const auto &p = t.points[i].position, &a = places.points[i].rollPitchYaw;
    char line[200];
    std::snprintf(line, sizeof line, "%.6f,%.5f,%.5f,%.5f,%.9f,%.9f,%.9f\n", t.points[i].time, p.x(), p.y(), p.z(), a.x(), -a.y(),
                  M_PI / 2 - a.z());
    text += line;
  }
  expectSame(readTrack(write("a.csv", text), {kDriveSystem, Units::System, {}, ""}), t, 1e-4, 1e-7);
}
TEST_F(TrackFile, ClocksInTables) {
  const auto clockOf = [&](const std::string& text, std::optional<Clock> said = {}) {
    return readTrack(write("a.csv", text), {0, Units::System, said, ""});
  };
  EXPECT_EQ(clockOf("utc_time,x,y,z\n44800,1,2,3\n").clock, Clock::UtcWeek);
  EXPECT_EQ(clockOf("time,x,y,z\n44800,1,2,3\n", Clock::UtcWeek).clock, Clock::UtcWeek);
  EXPECT_EQ(clockOf("gps_time,x,y,z\n1284035218,1,2,3\n").notes.size(), 1u);  // could count from 1970 or from 1980
  EXPECT_TRUE(clockOf("gps_time,x,y,z\n1284035218,1,2,3\n", Clock::GpsEpoch).notes.empty());
  // With its week the file leaves no choice.
  const Track fixed = clockOf("week,sow,x,y,z\n2123,44818,1,2,3\n", Clock::GpsWeek);
  EXPECT_EQ(fixed.clock, Clock::Unix);
  EXPECT_TRUE(fixed.clockKnown);
  EXPECT_NEAR(fixed.points[0].time, kDriveStart, 1e-6);
  EXPECT_EQ(fixed.notes.size(), 1u);
}
TEST_F(TrackFile, RtklibWeeksInUtc) {
  const auto at = [&](const std::string& clock) {
    return readTrack(
               write("a.pos",
                     "% program   : RTKPOST\n%  " + clock +
                         "  latitude(deg) longitude(deg)  height(m)   Q  ns\n2123  44800.000   48.1   11.5   540.1  1  9\n"))
        .points[0]
        .time;
  };
  EXPECT_NEAR(at("GPST"), kDriveStart - 18, 1e-6);
  EXPECT_NEAR(at("UTC"), kDriveStart, 1e-6);
  EXPECT_NEAR(at("JST"), kDriveStart - 9 * 3600, 1e-6);
}
TEST_F(TrackFile, RtklibSaysWhichHeights) {
  const auto notes = [&](const std::string& kind) {
    return readTrack(write("a.pos", "% (lat/lon/height=WGS84/" + kind +
                                        ",Q=1:fix)\n%  GPST  latitude(deg) longitude(deg)  height(m)   Q  ns\n"
                                        "2123  44818.000   48.1   11.5   540.1  1  9\n"))
        .notes.size();
  };
  EXPECT_EQ(notes("ellipsoidal"), 0u);
  EXPECT_EQ(notes("geodetic"), 1u);
}
TEST_F(TrackFile, SbetWithoutAccuracyOrAttitude) {
  Track t = shortTrack();
  for (auto& p : t.points) p.sigma = {0.01, 0.02, 0.03};
  writeTrack(t, at("a.sbet"));
  for (auto& p : t.points) p.sigma.setZero();
  // The old accuracy would be taken for that of the new positions.
  EXPECT_THROW(writeTrack(t, at("a.sbet")), std::runtime_error);
  EXPECT_TRUE(readTrack(at("a.sbet")).points[0].sigma.any());  // nothing was replaced
  t.attitude = false;
  writeTrack(t, at("b.sbet"));
  EXPECT_FALSE(readTrack(at("b.sbet")).attitude);
}
TEST_F(TrackFile, NmeaThatIsCutOffOrInvalid) {
  const std::string date = "$GNRMC,120000.00,A,4806.0000,N,01130.0000,E,0.1,,140920,,,A\n",
                    good = "$GNGGA,120000.00,4806.0000,N,01130.0000,E,4,12,0.6,500.0,M,47.0,M,1.0,0000\n";
  EXPECT_EQ(readTrack(write("a.nmea", date + good)).points.size(), 1u);
  const Track cut = readTrack(write("b.nmea", date + good + "$GNGGA,120001.00,4806.0000,N,01130.0000,E,4,12,0.6,500.0,M,4"));
  ASSERT_EQ(cut.points.size(), 1u);
  EXPECT_EQ(cut.notes.size(), 1u);
  // Receivers without a fix start in 1980.
  const std::string invalid = "$GNRMC,120000.00,V,,,,,,,060180,,,N\n";
  EXPECT_NEAR(readTrack(write("c.nmea", invalid + good + date)).points[0].time, kDriveStart + 86400 - 1600, 1e-6);
  EXPECT_THROW(readTrack(write("d.nmea", invalid + good)), std::runtime_error);
  // Accuracy may come before the position or after it.
  const std::string accuracy = "$GNGST,120000.00,0.1,,,,0.011,0.012,0.023\n";
  for (const auto& log : {date + accuracy + good, date + good + accuracy})
    EXPECT_LT((readTrack(write("e.nmea", log)).points[0].sigma - Vector3d(0.012, 0.011, 0.023)).norm(), 1e-12);
}
TEST_F(TrackFile, TumIsInMeters) {
  constexpr int kFlorida = 2236;
  const std::string text = "# time offset applied: none\n1700000000 100 200 30 0 0 0 1\n";
  const Track t = readTrack(write("a.tum", text), {kFlorida, Units::System, {}, ""});
  EXPECT_LT((t.points[0].position - Vector3d(100, 200, 30)).norm(), 1e-9);
  EXPECT_EQ(t.notes.size(), 1u);
  EXPECT_NEAR(readTrack(at("a.tum"), {kFlorida, Units::UsSurveyFeet, {}, ""}).points[0].position.x(), 100 * kUsSurveyFoot, 1e-9);
}
TEST_F(TrackFile, TumComesBackTheSame) {
  const Track t = shortTrack();
  writeTrack(t, at("a.tum"));
  expectSame(readTrack(at("a.tum"), {kDriveSystem, Units::System, {}, ""}), t, 2e-4, 1e-7);
  EXPECT_EQ(readTrack(at("a.tum")).frame, Track::Local);
}
TEST_F(TrackFile, WritesForCadAndMaps) {
  const Track t = shortTrack();
  writeTrack(t, at("a.dxf"));
  const std::string dxf = read("a.dxf");
  EXPECT_EQ(dxf.rfind("0\nSECTION\n2\nENTITIES\n0\nPOLYLINE\n", 0), 0u);
  std::size_t vertices = 0;
  for (auto at = dxf.find("VERTEX"); at != std::string::npos; at = dxf.find("VERTEX", at + 1)) ++vertices;
  EXPECT_EQ(vertices, 40u);
  EXPECT_NE(dxf.find("ENDSEC\n0\nEOF\n"), std::string::npos);
  writeTrack(t, at("a.kml"));
  EXPECT_NE(read("a.kml").find("<coordinates>\n11."), std::string::npos);
  writeTrack(t, at("a.geojson"));
  EXPECT_NE(read("a.geojson").find("\"LineString\",\"coordinates\":[\n[11."), std::string::npos);
  Track local = t;
  local.frame = Track::Local, local.epsg = 0;
  writeTrack(local, at("b.dxf"));
  EXPECT_THROW(writeTrack(local, at("b.sbet")), std::runtime_error);
  EXPECT_THROW(writeTrack(t, at("b.xyz")), std::runtime_error);
  EXPECT_FALSE(fs::exists(at("b.sbet")));
}
TEST_F(TrackFile, ClosesTheOutlineOnlyInDrawings) {
  const Track t = shortTrack();
  writeTrack(t, at("open.dxf"));
  writeTrack(t, at("closed.dxf"), Units::System, true);
  EXPECT_NE(read("open.dxf").find("66\n1\n70\n8\n"), std::string::npos);
  EXPECT_NE(read("closed.dxf").find("66\n1\n70\n9\n"), std::string::npos);
  const auto ends = [&](const char* name, const std::string& before, const std::string& after) {
    const std::string text = read(name);
    const auto from = text.find(before) + before.size(), to = text.rfind(after);
    const std::string inside = text.substr(from, to - from);
    return std::pair{inside.substr(0, inside.find('\n')), inside.substr(inside.rfind('\n', inside.size() - 2) + 1)};
  };
  for (const bool closed : {false, true}) {
    writeTrack(t, at("a.kml"), Units::System, closed);
    const auto kml = ends("a.kml", "<coordinates>\n", "</coordinates>");
    EXPECT_EQ(kml.first + "\n" == kml.second, closed);
    writeTrack(t, at("a.geojson"), Units::System, closed);
    const auto json = ends("a.geojson", "\"coordinates\":[\n", "]}}]}");
    EXPECT_EQ(json.first == json.second + ",", closed);
  }
  for (const char* name : {"a.csv", "a.sbet", "a.tum"}) {
    EXPECT_THROW(writeTrack(t, at(name), Units::System, true), std::runtime_error);
    EXPECT_FALSE(fs::exists(at(name)));
  }
}
TEST_F(TrackFile, ReadsMapFolders) {
  const Map map = driveMap();
  saveMap(map, at("map"));
  const Track t = readTrack(at("map"));
  EXPECT_EQ(t.epsg, kDriveSystem);
  ASSERT_EQ(t.points.size(), 301u);
  EXPECT_LT((t.points[99].position - driveAt(99).position - kDriveOrigin).norm(), 1e-3);
}

TEST_F(TrackFile, RefusesImpossibleDatesAndQualities) {
  const std::string head = "%  GPST  latitude(deg) longitude(deg)  height(m)   Q\n";
  const auto line = [&](const std::string& date, const std::string& quality) {
    return write("bad.pos", head + date + " 12:26:58.000 48.1 11.5 540 " + quality + "\n");
  };
  EXPECT_EQ(readTrack(line("2020/09/13", "1")).points.size(), 1u);
  EXPECT_THROW(readTrack(line("999999999/09/13", "1")), std::runtime_error);
  EXPECT_THROW(readTrack(line("2020/99/13", "1")), std::runtime_error);
  EXPECT_THROW(readTrack(line("2020/09/13", "1e30")), std::runtime_error);
}
