#pragma once
#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

namespace lio_sam_offline {

// Lines from a PLY file with `element edge`, such as certifying-map's edges-and-lines.ply or a drawing from other software.
struct Edge {
  Eigen::Vector3d a, b;  // as the file has them
  int kind = -1;         // 0 wall foot, 1 wall top, 2 corner, 3 pole, 4 grid on a wall, as certifying-map writes; -1: not said
};

struct Edges {
  std::vector<Edge> lines;
  std::optional<double> metres;  // what the file's unit is in metres, if its comments say
};

// Ascii or binary little-endian. Throws std::runtime_error if it cannot be read or holds no lines.
Edges readEdges(const std::string& path);

// Whether this is a PLY file with lines, from its header alone.
bool holdsEdges(const std::string& path);

}  // namespace lio_sam_offline
