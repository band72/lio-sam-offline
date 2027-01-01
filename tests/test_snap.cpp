#include <gtest/gtest.h>

#include <random>

#include "snap_landmark.hpp"
#include "las_read.hpp"
using namespace lio_sam_offline;
using P = Eigen::Vector2d;

namespace {

const auto kAll = [](std::size_t) { return true; };

// Ground all around, and things standing on it, each point a little off as a scanner sees it.
struct Site {
  MapCloud cloud;
  std::mt19937 random{1};
  double noise;
  explicit Site(double noise = 0.015, double size = 6) : noise(noise) {
    for (double x = -size; x < size; x += 0.15)
      for (double y = -size; y < size; y += 0.15) add({x, y}, 0);
  }
  void add(const P& at, double z) {
    std::normal_distribution<double> off(0, noise);
    pcl::PointXYZI q;
    q.x = float(at.x() + off(random)), q.y = float(at.y() + off(random)), q.z = float(z + off(random));
    cloud.push_back(q);
  }
  void wall(const P& a, const P& b, double top = 5) {
    const int n = int((b - a).norm() / 0.04);
    for (int i = 0; i <= n; ++i)
      for (double z = 0; z < top; z += 0.25) add(a + (b - a) * i / n, z);
  }
  // From `from` to `to` degrees.
  void round(const P& centre, double radius, double top = 5, double from = 0, double to = 360) {
    const int n = std::max(12, int(radius * 2 * M_PI / 0.04));
    for (int i = 0; i < n; ++i) {
      const double angle = (from + (to - from) * i / n) * M_PI / 180;
      for (double z = 0; z < top; z += 0.1) add(centre + radius * P(std::cos(angle), std::sin(angle)), z);
    }
  }
  std::optional<Snap> snap(const P& at, double reach = 0.6, const std::vector<P>& marks = {}) const {
    return snapTo(at, reach, marks, cloud, kAll);
  }
};

void expect(const std::optional<Snap>& s, SnapKind kind, const P& at, double within) {
  ASSERT_TRUE(s);
  EXPECT_EQ(int(s->kind), int(kind));
  EXPECT_LT((s->at - at).norm(), within) << s->at.transpose();
}

}  // namespace

TEST(Snap, FindsWhereTwoWallsMeet) {
  for (const double turn : {0.0, 0.3, 0.8, 2.0}) {
    const Eigen::Rotation2Dd r(turn);
    const P corner(1, -0.5);
    Site s;
    s.wall(corner, corner + r * P(4, 0));
    s.wall(corner, corner + r * P(0, 4));
    expect(s.snap(corner + r * P(-0.3, 0.2)), SnapKind::Corner, corner, 0.01);  // from outside
    expect(s.snap(corner + r * P(0.3, 0.3)), SnapKind::Corner, corner, 0.01);   // and inside
  }
}
TEST(Snap, FindsACornerThatWasNotQuiteScanned) {
  Site s;
  s.wall({0.12, 0}, {4, 0});  // rounded off by the scanner's beam
  s.wall({0, 0.12}, {0, 4});
  expect(s.snap({-0.2, -0.2}), SnapKind::Corner, {0, 0}, 0.015);
}
TEST(Snap, AverageOfManyNoisyPointsIsSharp) {  // 5 cm thick walls, as in real recordings
  Site s(0.05);
  s.wall({0, 0}, {4, 0});
  s.wall({0, 0}, {-2, 3});
  expect(s.snap({0.1, -0.3}), SnapKind::Corner, {0, 0}, 0.04);
}
TEST(Snap, TakesTheNearestCorner) {
  Site s;
  s.wall({0, 0}, {1.5, 0});
  s.wall({1.5, 0}, {1.5, 3});
  s.wall({0, 0}, {0, 3});
  expect(s.snap({0.2, -0.2}, 3), SnapKind::Corner, {0, 0}, 0.015);
  expect(s.snap({1.3, -0.2}, 3), SnapKind::Corner, {1.5, 0}, 0.015);
}
TEST(Snap, AWallAloneHasNoCorner) {
  Site s;
  s.wall({-4, 0}, {1, 0});
  const auto middle = s.snap({-1, 0.3});
  ASSERT_TRUE(middle);
  EXPECT_EQ(int(middle->kind), int(SnapKind::Wall));
  EXPECT_NEAR(middle->at.y(), 0, 0.06);
  EXPECT_EQ(int(s.snap({1.1, 0.1})->kind), int(SnapKind::Wall));  // its end
  // Two that would only meet if they were longer.
  s.wall({2.5, 1.5}, {2.5, 5});
  const auto between = s.snap({2.4, 0.1}, 1.6);
  ASSERT_TRUE(between);
  EXPECT_EQ(int(between->kind), int(SnapKind::Wall));
}
TEST(Snap, FindsTheMiddleOfAPole) {
  Site s;
  s.round({0.5, 0.5}, 0.1);
  expect(s.snap({0.3, 0.6}), SnapKind::Centre, {0.5, 0.5}, 0.01);
  Site half;  // seen from one side only
  half.round({0.5, 0.5}, 0.15, 5, 0, 180);
  expect(half.snap({0.5, 0.8}), SnapKind::Centre, {0.5, 0.5}, 0.03);
}
TEST(Snap, FindsTheMiddleOfATankFromItsRimOrItsMiddle) {
  Site s;
  s.round({0, 0}, 2.5, 4, 0, 200);
  expect(s.snap({0, 2.7}), SnapKind::Centre, {0, 0}, 0.03);
  expect(s.snap({0.1, 0.1}), SnapKind::Centre, {0, 0}, 0.03);
}
TEST(Snap, FindsATrunkUnderItsTree) {
  Site s;
  s.round({0, 0}, 0.15, 4);
  std::uniform_real_distribution<double> in(-1.5, 1.5);
  for (int i = 0; i < 6000; ++i) s.add({in(s.random), in(s.random)}, 3.5 + in(s.random) / 2);
  expect(s.snap({0.2, 0.2}), SnapKind::Centre, {0, 0}, 0.02);
}
TEST(Snap, FindsAPoleBesideACorner) {
  Site s;
  s.wall({0, 0}, {4, 0});
  s.wall({0, 0}, {0, 4});
  s.round({-0.8, -0.8}, 0.1);
  expect(s.snap({-0.7, -0.6}, 2), SnapKind::Centre, {-0.8, -0.8}, 0.015);
  expect(s.snap({-0.1, -0.2}, 2), SnapKind::Corner, {0, 0}, 0.015);
}
TEST(Snap, OpenGroundHasNothing) {
  Site s;
  EXPECT_FALSE(s.snap({0, 0}));
  EXPECT_FALSE(snapTo({0, 0}, 1, {}, {}, kAll));
}
TEST(Snap, MarksCountUnlessSomethingIsNearer) {
  Site s;
  s.round({0, 0}, 0.1);
  expect(s.snap({0.1, 0}, 5, {P(4, 0)}), SnapKind::Centre, {0, 0}, 0.01);
  expect(s.snap({3.6, 0}, 5, {P(4, 0)}), SnapKind::Mark, {4, 0}, 1e-9);
  EXPECT_FALSE(s.snap({3, 0}, 0.4, {P(4, 0)}));
}
TEST(Snap, HiddenPointsDoNotCount) {
  Site s;
  s.round({0, 0}, 0.1);
  EXPECT_FALSE(snapTo({0.1, 0}, 0.5, {}, s.cloud, [&](std::size_t i) { return s.cloud[i].z < 0.2f; }));
}

namespace {

// A path along x that comes by twice, 80 scans each way, and the scans of both passes in one map.
struct TwoPasses {
  Map map;
  std::vector<std::pair<std::size_t, MapCloud>> scans;
  TwoPasses() {
    for (int i = 0; i < 160; ++i) map.trajectory.push_back({double(i), {double(i < 80 ? i : 159 - i) - 40, -6, 2}, {0, 0, 0}});
  }
  void see(std::size_t keyframe, const Site& site) { scans.emplace_back(keyframe, site.cloud); }
  const Map& done() {
    map.cloud.reset(new MapCloud);
    map.sizes.assign(map.trajectory.size(), {0, 0});
    for (std::size_t k = 0; k < map.trajectory.size(); ++k)
      for (const auto& [of, cloud] : scans)
        if (of == k) *map.cloud += cloud, map.sizes[k].surfaces += std::uint32_t(cloud.size());
    return map;
  }
};

Site cornerAt(const P& at) {
  Site s;
  s.wall(at, at + P(4, 0)), s.wall(at, at + P(0, 4));
  return s;
}

}  // namespace

TEST(SnapLandmark, PlacesACornerAtItsFoot) {
  TwoPasses t;
  t.see(20, cornerAt({1, -0.5}));  // from 21 m away
  t.see(41, cornerAt({1, -0.5}));  // from beside it
  const auto s = snapLandmark(t.done(), {1.2, -0.3}, 0.6, kAll);
  ASSERT_TRUE(s);
  EXPECT_EQ(int(s->kind), int(SnapKind::Corner));
  EXPECT_LT((s->at - Eigen::Vector3d(1, -0.5, 0)).norm(), 0.03) << s->at.transpose();
  EXPECT_EQ(s->seen.keyframe, 41u);
  EXPECT_LT((positionOf(t.map, s->seen) - s->at).norm(), 1e-9);
}

TEST(SnapLandmark, PlacesAPoleAtItsFoot) {
  TwoPasses t;
  Site site;
  site.round({2, 1}, 0.1, 8);
  t.see(42, site);
  const auto s = snapLandmark(t.done(), {2.2, 1}, 0.6, kAll);
  ASSERT_TRUE(s);
  EXPECT_EQ(int(s->kind), int(SnapKind::Centre));
  EXPECT_LT((s->at - Eigen::Vector3d(2, 1, 0)).norm(), 0.03) << s->at.transpose();
}

TEST(SnapLandmark, KeepsTheTwoPassesApart) {
  // The second pass drifted, so the same corner is there twice.
  const P first(1, -0.5), second(1.12, -0.38);
  TwoPasses t;
  t.see(41, cornerAt(first)), t.see(118, cornerAt(second));
  const Map& map = t.done();
  const auto a = snapLandmark(map, first - P(0.1, 0.1), 0.6, kAll), b = snapLandmark(map, second + P(0.3, 0.02), 0.6, kAll);
  ASSERT_TRUE(a && b);
  EXPECT_EQ(a->seen.keyframe, 41u);
  EXPECT_LT((a->at.head<2>() - first).norm(), 0.02) << a->at.transpose();
  EXPECT_EQ(b->seen.keyframe, 118u);
  EXPECT_LT((b->at.head<2>() - second).norm(), 0.02) << b->at.transpose();
}

TEST(SnapLandmark, TakesBothPassesWhereEachSawOneWall) {
  const P corner(1, -0.5);
  Site one, other;
  one.wall(corner, corner + P(4, 0)), other.wall(corner, corner + P(0, 4));
  TwoPasses t;
  t.see(41, one), t.see(118, other);
  const auto s = snapLandmark(t.done(), {1.1, -0.4}, 0.6, kAll);
  ASSERT_TRUE(s);
  EXPECT_LT((s->at.head<2>() - corner).norm(), 0.03) << s->at.transpose();
}

TEST(SnapLandmark, FindsTheFootWhenTheGroundIsHidden) {
  TwoPasses t;
  t.see(41, cornerAt({1, -0.5}));
  const Map& map = t.done();
  const auto s = snapLandmark(map, {1.2, -0.3}, 0.6, [&](std::size_t i) { return (*map.cloud)[i].z > 0.3f; });
  ASSERT_TRUE(s);
  EXPECT_NEAR(s->at.z(), 0, 0.03);
}

TEST(SnapLandmark, LeavesWallsGroundAndMapsWithoutScansAlone) {
  TwoPasses t;
  t.see(41, cornerAt({1, -0.5}));
  Map map = t.done();
  EXPECT_FALSE(snapLandmark(map, {3.5, -0.4}, 0.6, kAll));  // a wall has no place to come back to
  EXPECT_FALSE(snapLandmark(map, {-4, -4}, 0.6, kAll));
  EXPECT_TRUE(snapLandmark(map, {1, -0.5}, 0.6, kAll));
  map.sizes.clear();
  EXPECT_FALSE(snapLandmark(map, {1, -0.5}, 0.6, kAll));
  EXPECT_FALSE(snapLandmark(Map{}, {1, -0.5}, 0.6, kAll));
}

TEST(SnapLandmark, FindsFeetInALasFileWhichHasNoScans) {
  Site site;
  site.wall({1, -0.5}, {5, -0.5}), site.wall({1, -0.5}, {1, 3.5}), site.round({-6, 2}, 0.1, 8);
  Map map;
  map.cloud.reset(new MapCloud(site.cloud));
  map.las = std::make_shared<LasInfo>();
  const auto corner = snapLandmark(map, {1.2, -0.3}, 0.6, kAll), pole = snapLandmark(map, {-5.8, 2}, 0.6, kAll);
  ASSERT_TRUE(corner && pole);
  EXPECT_EQ(int(corner->kind), int(SnapKind::Corner));
  EXPECT_LT((corner->at - Eigen::Vector3d(1, -0.5, 0)).norm(), 0.03) << corner->at.transpose();
  EXPECT_EQ(int(pole->kind), int(SnapKind::Centre));
  EXPECT_LT((pole->at - Eigen::Vector3d(-6, 2, 0)).norm(), 0.03) << pole->at.transpose();
  EXPECT_FALSE(snapLandmark(map, {3.5, -0.4}, 0.6, kAll));
}

TEST(SnapLandmark, PrefersThePassThatCameClose) {
  // The way back is 40 m off and sees the pole less exactly; but further out it is another copy, and that one can be meant.
  for (const double shift : {0.06, 0.4}) {
    TwoPasses t;
    for (std::size_t k = 80; k < 160; ++k) t.map.trajectory[k].position.y() -= 40;
    Site near, far;
    near.round({2, 1}, 0.1), far.round({2 + shift, 1}, 0.1);
    t.see(42, near), t.see(117, far);
    const auto s = snapLandmark(t.done(), {2.25 + shift, 1}, 0.6, kAll);
    ASSERT_TRUE(s);
    const bool other = shift > 0.1;
    EXPECT_EQ(s->seen.keyframe, other ? 117u : 42u) << shift;
    EXPECT_LT((s->at - Eigen::Vector3d(other ? 2 + shift : 2, 1, 0)).norm(), 0.03) << s->at.transpose();
  }
}

// A few echoes from far below the ground, as glass and puddles give, must not lower the ground and with it all that is looked at.
TEST(Snap, FindsACornerDespiteStrayPointsBelowTheGround) {
  MapCloud cloud;
  const auto add = [&](double x, double y, double z) {
    pcl::PointXYZI p;
    p.x = float(x), p.y = float(y), p.z = float(z);
    cloud.push_back(p);
  };
  for (double x = 0; x < 12; x += 0.25)
    for (double y = 0; y < 12; y += 0.25) add(x, y, 0);
  for (double z = 0.05; z < 3; z += 0.1)
    for (double s = 0; s < 4; s += 0.03) add(6 - s, 6, z), add(6, 6 + s, z);
  add(6.3, 5.7, -5), add(5.2, 6.8, -4.6);
  const auto snap = lio_sam_offline::snapTo({6.1, 5.9}, 0.5, {}, cloud, [](std::size_t) { return true; });
  ASSERT_TRUE(snap);
  EXPECT_EQ(snap->kind, lio_sam_offline::SnapKind::Corner);
  EXPECT_LT((snap->at - Eigen::Vector2d(6, 6)).norm(), 0.05);
}
