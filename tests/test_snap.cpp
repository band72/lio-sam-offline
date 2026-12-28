#include <gtest/gtest.h>

#include <random>

#include "snap.hpp"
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
