#include <gtest/gtest.h>

#include <cmath>

#include "lio_sam_offline/gnss.hpp"
using namespace lio_sam_offline;

static GnssFix fix(double t, double lat, double lon, double alt, int status = 0) {
  GnssFix f;
  f.stampNs = static_cast<std::int64_t>(t * 1e9);
  f.status = status;
  f.latitude = lat;
  f.longitude = lon;
  f.altitude = alt;
  return f;
}

TEST(Gnss, LocalTrackIsEastNorthUpMetres) {
  auto t = toLocalTrack({fix(1, 45, -71, 10), fix(2, 45.001, -71, 12), fix(3, 45, -70.999, 10)});
  ASSERT_EQ(t.size(), 3u);
  EXPECT_NEAR(t[0].position.norm(), 0, 1e-9);
  EXPECT_NEAR(t[1].position.y(), 111.13, 0.05);  // WGS84 metres per 0.001 deg at 45 N
  EXPECT_NEAR(t[1].position.z(), 2, 1e-9);
  EXPECT_NEAR(t[2].position.x(), 78.85, 0.05);
  EXPECT_DOUBLE_EQ(t[2].time, 3);
}
TEST(Gnss, DropsEntriesWithoutAFix) {
  EXPECT_EQ(toLocalTrack({fix(1, 0, 0, 0, -1), fix(2, 45, -71, 0), fix(3, NAN, NAN, NAN)}).size(), 1u);
}
TEST(Gnss, FitRecoversHeadingAndOffset) {
  std::vector<TrajectoryPoint> path{{0, {0, 0, 0}}, {1, {10, 0, 0}}, {2, {10, 5, 1}}, {3, {0, 5, 1}}}, track;
  for (auto& p : path) track.push_back({p.time, {-p.position.y() + 100, p.position.x() - 50, p.position.z() + 30}});
  auto f = fitTrack(track, path);
  ASSERT_EQ(f.size(), 4u);
  for (int i = 0; i < 4; ++i) EXPECT_NEAR((f[i].position - path[i].position).norm(), 0, 1e-9);
}
TEST(Gnss, FitNeedsOverlapInTime) {
  std::vector<TrajectoryPoint> path{{0, {0, 0, 0}}, {1, {1, 0, 0}}, {2, {1, 1, 0}}}, late = path;
  for (auto& p : late) p.time += 100;
  EXPECT_TRUE(fitTrack(late, path).empty());
}
