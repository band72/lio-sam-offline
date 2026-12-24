#include "lio_sam_offline/loop_closure.hpp"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>

#include <Eigen/Eigenvalues>
#include <algorithm>

#include "lio_sam_offline/imu.hpp"

namespace lio_sam_offline {
namespace {

constexpr float kSpacing = 1.0f;           // metres between the keyframes that make up an area
constexpr float kFineReach = 1.0f;         // metres; the last alignment ignores pairs further apart
constexpr float kOnTarget = 0.5f;          // metres
constexpr double kMinOverlap = 0.7;        // good campus matches reach 0.82 to 0.88, failed ones 0.53 at most
constexpr double kMinKnownOverlap = 0.55;  // just above the failed ones

float distance(const Keyframe& a, const Keyframe& b) {
  return Eigen::Vector3f(a.pose.x - b.pose.x, a.pose.y - b.pose.y, a.pose.z - b.pose.z).norm();
}

MapCloud::Ptr thin(const MapCloud& cloud, float leaf) {
  pcl::VoxelGrid<pcl::PointXYZI> grid;
  grid.setLeafSize(leaf, leaf, leaf);
  grid.setInputCloud(cloud.makeShared());
  MapCloud::Ptr out(new MapCloud);
  grid.filter(*out);
  return out;
}

bool align(const MapCloud::Ptr& scan, const MapCloud::Ptr& area, float reach, Eigen::Matrix4f& pose) {
  pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
  icp.setMaxCorrespondenceDistance(reach);
  icp.setMaximumIterations(50);
  icp.setTransformationEpsilon(1e-6);
  icp.setEuclideanFitnessEpsilon(1e-6);
  icp.setInputSource(scan);
  icp.setInputTarget(area);
  MapCloud unused;
  icp.align(unused, pose);
  pose = icp.getFinalTransformation();
  return icp.hasConverged() && pose.allFinite();
}

struct Overlap {
  double share;       // of the scan's points that lie within `nearby` of the area
  double meanSquare;  // squared distance of those within kFineReach
};
Overlap overlap(const MapCloud& scan, const pcl::KdTreeFLANN<pcl::PointXYZI>& tree, const Eigen::Matrix4f& pose, float nearby) {
  MapCloud placed;
  pcl::transformPointCloud(scan, placed, pose);
  std::size_t reached = 0, on = 0;
  double squares = 0;
  pcl::Indices index;
  std::vector<float> squared;
  for (const auto& p : placed) {
    if (tree.nearestKSearch(p, 1, index, squared) < 1 || squared[0] > kFineReach * kFineReach) continue;
    ++reached;
    squares += squared[0];
    on += squared[0] <= nearby * nearby;
  }
  return {double(on) / double(scan.size()), reached ? squares / double(reached) : 0};
}

// The flat surface around each area point, worked out when first needed.
class Surfaces {
 public:
  explicit Surfaces(const MapCloud& area) : area_(area), known_(area.size(), false), normals_(area.size()) {}

  // Zero if the neighbours do not form a surface.
  const Eigen::Vector3d& normal(int i, const pcl::KdTreeFLANN<pcl::PointXYZI>& tree) {
    if (known_[i]) return normals_[i];
    known_[i] = true;
    normals_[i].setZero();
    if (tree.nearestKSearch(area_[i], 10, index_, squared_) < 10) return normals_[i];
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const int j : index_) mean += area_[j].getVector3fMap().cast<double>() / 10;
    Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
    for (const int j : index_) {
      const Eigen::Vector3d d = area_[j].getVector3fMap().cast<double>() - mean;
      spread += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> axes(spread);
    if (axes.eigenvalues()(0) < 0.1 * axes.eigenvalues()(1)) normals_[i] = axes.eigenvectors().col(0);
    return normals_[i];
  }

 private:
  const MapCloud& area_;
  std::vector<bool> known_;
  std::vector<Eigen::Vector3d> normals_;
  pcl::Indices index_;
  std::vector<float> squared_;
};

// Slides the scan along walls and ground instead of snapping it to single points, which is more
// precise once it is nearly in place. Fails where the surfaces leave a direction open, as along a
// bare corridor: any position there would look like a match.
bool alignToSurfaces(const MapCloud& scan, const MapCloud& area, const pcl::KdTreeFLANN<pcl::PointXYZI>& tree,
                     Eigen::Matrix4f& pose) {
  constexpr double kSoft = 0.1;      // metres; pairs further apart than this count for less
  constexpr double kMinHold = 0.01;  // share of the surfaces that must hold every direction
  Surfaces surfaces(area);
  Eigen::Isometry3d t;
  t.matrix() = pose.cast<double>();
  t.linear() = Eigen::Quaterniond(t.linear()).normalized().toRotationMatrix();
  Eigen::Vector3d centre = Eigen::Vector3d::Zero();
  for (const auto& p : scan) centre += p.getVector3fMap().cast<double>() / double(scan.size());
  double size = 0;
  for (const auto& p : scan) size += (p.getVector3fMap().cast<double>() - centre).norm() / double(scan.size());

  pcl::Indices index;
  std::vector<float> squared;
  for (int round = 0; round < 50; ++round) {
    Eigen::Matrix<double, 6, 6> hold = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> pull = Eigen::Matrix<double, 6, 1>::Zero();
    double total = 0;
    const Eigen::Vector3d pivot = t * centre;
    for (const auto& p : scan) {
      const Eigen::Vector3d q = t * p.getVector3fMap().cast<double>();
      pcl::PointXYZI at;
      at.getVector3fMap() = q.cast<float>();
      if (tree.nearestKSearch(at, 1, index, squared) < 1 || squared[0] > kFineReach * kFineReach) continue;
      const Eigen::Vector3d& n = surfaces.normal(index[0], tree);
      if (n.isZero()) continue;
      const double gap = n.dot(q - area[index[0]].getVector3fMap().cast<double>());
      const double weight = 1 / (1 + gap * gap / (kSoft * kSoft));
      Eigen::Matrix<double, 6, 1> row;
      row << (q - pivot).cross(n) / size, n;  // turning, scaled to compare with moving
      hold += weight * row * row.transpose();
      pull -= weight * gap * row;
      total += weight;
    }
    if (total < 100) return false;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> solver(hold / total);
    if (solver.eigenvalues()(0) < kMinHold) return false;
    Eigen::Matrix<double, 6, 1> step = hold.ldlt().solve(pull);
    step.head<3>() /= size;
    if (!step.allFinite()) return false;
    const double turn = step.head<3>().norm(), move = step.tail<3>().norm();
    const Eigen::AngleAxisd rotation(turn, turn > 0 ? Eigen::Vector3d(step.head<3>() / turn) : Eigen::Vector3d::UnitZ());
    t = Eigen::Translation3d(pivot + step.tail<3>()) * rotation * Eigen::Translation3d(-pivot) * t;
    if (turn < 1e-5 && move < 1e-4) break;
  }
  pose = t.matrix().cast<float>();
  return true;
}

}  // namespace

std::optional<LoopCandidate> findLoop(const std::vector<Keyframe>& keyframes, const Config& config) {
  if (keyframes.empty()) return std::nullopt;
  const auto& last = keyframes.back();
  const auto old = [&](const Keyframe& k) {
    return toSeconds(last.stampNs) - toSeconds(k.stampNs) > config.historyKeyframeSearchTimeDiff;
  };
  std::optional<std::size_t> nearest;
  float best = config.historyKeyframeSearchRadius;
  for (std::size_t i = 0; i < keyframes.size() && old(keyframes[i]); ++i)
    if (const float d = distance(keyframes[i], last); d < best) best = d, nearest = i;
  if (!nearest) return std::nullopt;

  LoopCandidate loop{keyframes.size() - 1, *nearest, {*nearest}};
  for (const int direction : {-1, 1}) {
    std::size_t from = *nearest;
    int left = config.historyKeyframeSearchNum;
    for (auto i = static_cast<std::ptrdiff_t>(*nearest) + direction; left > 0 && i >= 0 && old(keyframes[i]); i += direction) {
      if (distance(keyframes[i], keyframes[from]) < 0.99f * kSpacing) continue;
      loop.beforeArea.push_back(from = std::size_t(i));
      --left;
    }
  }
  std::sort(loop.beforeArea.begin(), loop.beforeArea.end());
  return loop;
}

static std::optional<PlaceMatch> match(const MapCloud& scanCloud, const MapCloud& areaCloud, const Config& config,
                                       double minOverlap) {
  if (scanCloud.empty() || areaCloud.empty()) return std::nullopt;
  const auto scan = thin(scanCloud, config.mappingSurfLeafSize), area = thin(areaCloud, config.mappingSurfLeafSize);
  if (scan->size() < 300 || area->size() < 1000) return std::nullopt;

  // A wide reach finds the place despite drift. Narrowing it leaves out what only one side saw.
  Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
  // The wide search does not need detail.
  for (float reach = 2 * config.historyKeyframeSearchRadius; reach > 2 * kFineReach; reach /= 3) {
    const float leaf = std::max(config.mappingSurfLeafSize, reach / 20);
    if (!align(thin(*scan, leaf), thin(*area, leaf), reach, pose)) return std::nullopt;
  }
  pcl::KdTreeFLANN<pcl::PointXYZI> tree;
  tree.setInputCloud(area);
  if (overlap(*scan, tree, pose, 2 * kOnTarget).share < 0.7 * minOverlap) return std::nullopt;  // saves the slower step below
  if (!alignToSurfaces(*scan, *area, tree, pose)) return std::nullopt;

  const Overlap found = overlap(*scan, tree, pose, kOnTarget);
  if (found.share < minOverlap) return std::nullopt;
  return PlaceMatch{Eigen::Affine3f(pose), found.share,
                    found.share >= kMinOverlap && found.meanSquare <= config.historyKeyframeFitnessScore};
}

std::optional<Eigen::Affine3f> matchPlaces(const MapCloud& scan, const MapCloud& area, const Config& config) {
  const auto found = match(scan, area, config, kMinOverlap);
  if (!found || !found->clear) return std::nullopt;
  return found->fix;
}

std::optional<PlaceMatch> matchKnownPlace(const MapCloud& scan, const MapCloud& area, const Config& config) {
  return match(scan, area, config, kMinKnownOverlap);
}

}  // namespace lio_sam_offline
