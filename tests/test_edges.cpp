#include <gtest/gtest.h>
#include "../src/platform.hpp"

#include <cstring>
#include <filesystem>
#include <fstream>

#include "edges.hpp"
#include "lines.hpp"

using namespace lio_sam_offline;
using V = Eigen::Vector3d;

namespace {

std::string file(const std::string& name, const std::string& text) {
  const auto path =
      (std::filesystem::temp_directory_path() / ("edges_" + std::to_string(platform::processId()) + "_" + name)).string();
  std::ofstream(path, std::ios::binary) << text;
  return path;
}

template <class T>
void put(std::string& out, T value) {
  char bytes[sizeof value];
  std::memcpy(bytes, &value, sizeof value);
  out.append(bytes, sizeof value);
}

const std::string kHead = "ply\nformat ascii 1.0\nelement vertex 2\nproperty double x\nproperty double y\nproperty double z\n";

}  // namespace

TEST(Edges, ReadsWhatCertifyingMapWritesInFullCoordinates) {
  const auto path = file("made.ply", "");
  writeLines({{V(1, 2, 3), V(4, 2, 3), SegmentKind::Ground}, {V(1, 2, 3), V(1, 2, 7), SegmentKind::Corner}},
             V(436500, 3352200, 0), 32617, path);
  EXPECT_TRUE(holdsEdges(path));
  const auto e = readEdges(path);
  ASSERT_EQ(e.lines.size(), 2u);
  EXPECT_LT((e.lines[0].a - V(436501, 3352202, 3)).norm(), 1e-3);
  EXPECT_LT((e.lines[1].b - V(436501, 3352202, 7)).norm(), 1e-3);
  EXPECT_EQ(e.lines[0].kind, 0);
  EXPECT_EQ(e.lines[1].kind, 2);
  EXPECT_EQ(e.meters, 1.0);
}

TEST(Edges, KnowsFeet) {
  const auto path = file("feet.ply", "");
  writeLines({{V(0, 0, 0), V(1, 0, 0), SegmentKind::Pole}}, V::Zero(), 0, path, Units::UsSurveyFeet);
  const auto e = readEdges(path);
  ASSERT_TRUE(e.meters);
  EXPECT_NEAR(*e.meters, 1200.0 / 3937, 1e-12);
}

TEST(Edges, ReadsABinaryFileOfOtherSoftware) {
  std::string text =
      "ply\nformat binary_little_endian 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\n"
      "property uchar red\nelement face 1\nproperty list uchar int vertex_indices\n"
      "element edge 1\nproperty int vertex1\nproperty int vertex2\nend_header\n";
  for (const float x : {1.5f, 2.5f}) put(text, x), put(text, 4.f), put(text, 5.f), put(text, std::uint8_t{200});
  put(text, std::uint8_t{3}), put(text, 0), put(text, 1), put(text, 0);
  put(text, 0), put(text, 1);
  const auto e = readEdges(file("binary.ply", text));
  ASSERT_EQ(e.lines.size(), 1u);
  EXPECT_EQ(e.lines[0].a, V(1.5, 4, 5));
  EXPECT_EQ(e.lines[0].b, V(2.5, 4, 5));
  EXPECT_EQ(e.lines[0].kind, -1);
  EXPECT_FALSE(e.meters);
}

TEST(Edges, RefusesWhatHoldsNoSoundLines) {
  const std::string edge = "element edge 1\nproperty int vertex1\nproperty int vertex2\nend_header\n";
  const auto points = file("points.ply", kHead + "end_header\n0 0 0\n1 1 1\n");
  EXPECT_FALSE(holdsEdges(points));
  EXPECT_THROW(readEdges(points), std::runtime_error);
  EXPECT_THROW(readEdges(file("far.ply", kHead + edge + "0 0 0\n1 1 1\n0 2\n")), std::runtime_error);
  EXPECT_THROW(readEdges(file("short.ply", kHead + edge + "0 0 0\n")), std::runtime_error);
  EXPECT_THROW(readEdges(file("not.ply", "hello\n")), std::runtime_error);
  EXPECT_THROW(readEdges("/no/such/file.ply"), std::runtime_error);
}
