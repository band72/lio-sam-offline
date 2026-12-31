#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>

#include "lines.hpp"

using namespace lio_sam_offline;
using V = Eigen::Vector3d;

namespace {

void add(MapCloud& c, double x, double y, double z) {
  pcl::PointXYZI p;
  p.x = float(x), p.y = float(y), p.z = float(z);
  c.push_back(p);
}

// Ground, two 6 m walls 4 m high that meet at (10, 5), and a pole 3 m high at (25, 5).
MapCloud corner(bool built = true) {
  MapCloud c;
  for (double x = 0; x < 30; x += 0.25)
    for (double y = 0; y < 14; y += 0.25) add(c, x, y, 0);
  if (!built) return c;
  for (double z = 0.05; z < 4.01; z += 0.15) {
    for (double s = 0; s < 6; s += 0.03) add(c, 10 - s, 5, z), add(c, 10, 5 + s, z);
    if (z < 3.01)
      for (int i = 0; i < 24; ++i) add(c, 25 + 0.1 * std::cos(i * M_PI / 12), 5 + 0.1 * std::sin(i * M_PI / 12), z);
  }
  return c;
}

std::vector<Segment> ofKind(const std::vector<Segment>& all, SegmentKind kind) {
  std::vector<Segment> out;
  for (const auto& s : all)
    if (s.kind == kind) out.push_back(s);
  return out;
}

}  // namespace

TEST(BoardSubs, FindsTheLinesOfAHouseCornerAndAPole) {
  const auto lines = linesOf(corner());
  EXPECT_EQ(ofKind(lines, SegmentKind::Ground).size(), 2u);
  EXPECT_EQ(ofKind(lines, SegmentKind::Top).size(), 2u);
  const auto edges = ofKind(lines, SegmentKind::Corner);
  ASSERT_EQ(edges.size(), 1u);
  EXPECT_LT((edges[0].a - V(10, 5, 0)).norm(), 0.06);
  EXPECT_LT((edges[0].b - V(10, 5, 4)).norm(), 0.2);
  const auto poles = ofKind(lines, SegmentKind::Pole);
  ASSERT_EQ(poles.size(), 1u);
  EXPECT_LT((poles[0].a - V(25, 5, 0)).norm(), 0.06);
  EXPECT_NEAR(poles[0].b.z(), 3, 0.2);
  for (const auto& s : ofKind(lines, SegmentKind::Ground)) EXPECT_NEAR((s.b - s.a).norm(), 6, 0.2);
}

TEST(BoardSubs, OpenGroundHasNoLines) { EXPECT_TRUE(linesOf(corner(false)).empty()); }

TEST(BoardSubs, AClumpOfBushesHasNoWalls) {
  MapCloud c = corner(false);
  std::mt19937 random(7);
  std::uniform_real_distribution<double> x(10, 14), y(5, 8), z(0.3, 2.0);
  for (int i = 0; i < 40000; ++i) add(c, x(random), y(random), z(random));
  EXPECT_TRUE(linesOf(c).empty()) << linesOf(c).size();
}

TEST(BoardSubs, WritesLinesAsPlyEdgesInFullCoordinates) {
  const auto path = (std::filesystem::temp_directory_path() / "board_subs_lines.ply").string();
  writeLines({{V(1, 2, 3), V(4, 2, 3), SegmentKind::Ground}}, V(436500, 3352200, 0), 32617, path);
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  EXPECT_NE(text.str().find("element edge 1"), std::string::npos) << text.str();
  EXPECT_NE(text.str().find("property double x"), std::string::npos);
  EXPECT_NE(text.str().find("comment EPSG 32617"), std::string::npos);
  EXPECT_NE(text.str().find("436501.0000 3352202.0000 3.0000"), std::string::npos);
  std::filesystem::remove(path);
}
