#include <gtest/gtest.h>

#include <cmath>

#include "lio_sam_offline/mapper.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

namespace {

Config gpsConfig() {
  Config c = boxConfig();
  c.imuAccNoise = 0.1f;
  c.imuGyrNoise = 0.01f;
  c.imuAccBiasN = 1e-3f;
  c.imuGyrBiasN = 1e-4f;
  c.imuRPYWeight = 0;
  c.gpsFactors = true;
  c.gpsSampleDistance = 0.2f;
  return c;
}
// A fix `east` metres east of a place, as a receiver reports it.
GnssFix fix(double t, double east, double variance = 1e-4, int status = 0) {
  GnssFix f;
  f.stampNs = std::llround(t * 1e9);
  f.status = status;
  f.latitude = 30;
  f.longitude = -83 + east / (6378137.0 * std::cos(30 * M_PI / 180)) * 180 / M_PI;
  f.altitude = 10;
  f.varianceEast = f.varianceNorth = f.varianceUp = variance;
  return f;
}
// 0.5 m/s along the map's y for 4 s. GPS, whose axes are turned against the map's, says `stretch` times as far.
double travelled(const Config& c, double stretch, double variance = 1e-4, int status = 0, SlamLog* log = nullptr,
                 double wildAt = -1) {
  Mapper m(c);
  int next = 0;
  for (int i = -50; i <= 40 * 50 + 50; ++i) {
    const double t = 100 + i * 0.002;
    if (next < 40 && t >= 100 + 0.1 * next) m.addScan(boxScan(100 + 0.1 * next, 0, 0.05 * next, 0, {0, 0.5})), ++next;
    if (i % 100 == 0) m.addGnss(fix(t, stretch * 0.5 * (t - 100) + (std::abs(t - wildAt) < 0.05 ? 50 : 0), variance, status));
    auto s = imuAt(t);
    s.linearAcceleration.z() = 9.80511;
    m.addImu(s);
  }
  m.finish();
  if (log) *log = m.slamLog();
  const auto& a = m.keyframes().front().pose;
  const auto& b = m.keyframes().back().pose;
  return std::hypot(b.x - a.x, b.y - a.y);
}

}  // namespace

TEST(GpsSlam, GoodFixesBendThePath) {
  Config off = gpsConfig();
  off.gpsFactors = false;
  const double without = travelled(off, 1.2), with = travelled(gpsConfig(), 1.2);
  EXPECT_GT(with, without + 0.08) << without << " " << with;
}

TEST(GpsSlam, NoisyOrMissingFixesChangeNothing) {
  Config off = gpsConfig();
  off.gpsFactors = false;
  const double without = travelled(off, 1.2);
  EXPECT_NEAR(travelled(gpsConfig(), 1.2, 25.0), without, 1e-6);      // worse than gpsCovThreshold
  EXPECT_NEAR(travelled(gpsConfig(), 1.2, 1e-4, -1), without, 1e-6);  // no fix
}

TEST(GpsSlam, AFixThatJumpsAwayIsLeftOut) {
  const double clean = travelled(gpsConfig(), 1.2), wild = travelled(gpsConfig(), 1.2, 1e-4, 0, nullptr, 102.0);
  EXPECT_NEAR(wild, clean, 0.05);
}

TEST(GpsSlam, SaysWhenTheFixesCouldNotBeUsedOrDisagree) {
  SlamLog log;
  travelled(gpsConfig(), 1.2, 25.0, 0, &log);
  ASSERT_EQ(log.events.size(), 1u);
  EXPECT_EQ(log.events[0].kind, SlamEvent::GpsUnused);
  travelled(gpsConfig(), 3.0, 1e-4, 0, &log);  // 6 m for 2 m travelled: the two cannot both be right
  bool disagrees = false;
  for (const auto& e : log.events) disagrees = disagrees || e.kind == SlamEvent::GpsDisagrees;
  EXPECT_TRUE(disagrees);
}
