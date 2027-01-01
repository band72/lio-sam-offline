#include "../plugins/gps-slam/gps_slam.hpp"
#include "lio_sam_offline/map_optimization.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/core.hpp>
#include <unordered_map>

#include "big_stack.hpp"
#include "lio_sam_offline/imu.hpp"
#include "lio_sam_offline/loop_closure.hpp"
#include <cstdio>

namespace lio_sam_offline {
namespace {

using Point = pcl::PointXYZI;
constexpr double kPi = 3.14159265358979323846;

float distance(const Point& a, const Point& b) {
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

Point transformed(const Eigen::Affine3f& t, const Point& p) {
  Point q;
  q.x = t(0, 0) * p.x + t(0, 1) * p.y + t(0, 2) * p.z + t(0, 3);
  q.y = t(1, 0) * p.x + t(1, 1) * p.y + t(1, 2) * p.z + t(1, 3);
  q.z = t(2, 0) * p.x + t(2, 1) * p.y + t(2, 2) * p.z + t(2, 3);
  q.intensity = p.intensity;
  return q;
}

MapCloud transformed(const Eigen::Affine3f& t, const MapCloud& cloud) {
  MapCloud out;
  out.reserve(cloud.size());
  for (const auto& p : cloud) out.push_back(transformed(t, p));
  return out;
}

// The angle `weight` of the way from a to b, going the short way round.
float blendAngle(double a, double b, double weight) {
  return static_cast<float>(std::remainder(a + weight * std::remainder(b - a, 2 * kPi), 2 * kPi));
}

gtsam::Pose3 toGtsam(const Pose& p) { return {gtsam::Rot3::RzRyRx(p.roll, p.pitch, p.yaw), gtsam::Point3(p.x, p.y, p.z)}; }

Pose fromGtsam(const gtsam::Pose3& p) {
  Pose out;
  out.roll = static_cast<float>(p.rotation().roll());
  out.pitch = static_cast<float>(p.rotation().pitch());
  out.yaw = static_cast<float>(p.rotation().yaw());
  out.x = static_cast<float>(p.x());
  out.y = static_cast<float>(p.y());
  out.z = static_cast<float>(p.z());
  return out;
}

pcl::VoxelGrid<Point> voxelGrid(float leaf) {
  pcl::VoxelGrid<Point> grid;
  grid.setLeafSize(leaf, leaf, leaf);
  return grid;
}

MapCloud::Ptr thin(pcl::VoxelGrid<Point>& grid, const MapCloud& cloud) {
  MapCloud::Ptr out(new MapCloud);
  if (cloud.empty()) return out;
  grid.setInputCloud(cloud.makeShared());
  grid.filter(*out);
  return out;
}

// How far a scan point is from the edge or plane it belongs to, and in which direction.
struct Match {
  std::uint8_t valid = 0;  // not vector<bool>: threads write neighboring entries
  Point direction{};       // scaled unit vector, with the scaled distance in `intensity`
};

Match matchToEdge(const Point& p, const pcl::KdTreeFLANN<Point>& tree, const MapCloud& map) {
  pcl::Indices index;
  std::vector<float> squared;
  if (tree.nearestKSearch(p, 5, index, squared) < 5 || !(squared[4] < 1.0)) return {};

  float cx = 0, cy = 0, cz = 0;
  for (const int j : index) cx += map[j].x, cy += map[j].y, cz += map[j].z;
  cx /= 5, cy /= 5, cz /= 5;
  float a11 = 0, a12 = 0, a13 = 0, a22 = 0, a23 = 0, a33 = 0;
  for (const int j : index) {
    const float ax = map[j].x - cx, ay = map[j].y - cy, az = map[j].z - cz;
    a11 += ax * ax, a12 += ax * ay, a13 += ax * az;
    a22 += ay * ay, a23 += ay * az, a33 += az * az;
  }
  a11 /= 5, a12 /= 5, a13 /= 5, a22 /= 5, a23 /= 5, a33 /= 5;
  const cv::Matx33f spread(a11, a12, a13, a12, a22, a23, a13, a23, a33);
  cv::Matx31f values;
  cv::Matx33f axes;
  cv::eigen(spread, values, axes);
  if (!(values(0) > 3 * values(1))) return {};  // the neighbors do not form a line

  const float x0 = p.x, y0 = p.y, z0 = p.z;
  const float x1 = cx + 0.1 * axes(0, 0), y1 = cy + 0.1 * axes(0, 1), z1 = cz + 0.1 * axes(0, 2);
  const float x2 = cx - 0.1 * axes(0, 0), y2 = cy - 0.1 * axes(0, 1), z2 = cz - 0.1 * axes(0, 2);
  const float nz = (x0 - x1) * (y0 - y2) - (x0 - x2) * (y0 - y1);
  const float ny = (x0 - x1) * (z0 - z2) - (x0 - x2) * (z0 - z1);
  const float nx = (y0 - y1) * (z0 - z2) - (y0 - y2) * (z0 - z1);
  const float area = std::sqrt(nz * nz + ny * ny + nx * nx);
  const float length = std::sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) + (z1 - z2) * (z1 - z2));
  if (!(area > 0)) return {};  // exactly on the line: no direction
  const float gap = area / length;
  const float s = 1 - 0.9 * std::fabs(gap);
  if (!(s > 0.1)) return {};
  Match m;
  m.valid = 1;
  m.direction.x = s * (((y1 - y2) * nz + (z1 - z2) * ny) / area / length);
  m.direction.y = s * (-((x1 - x2) * nz - (z1 - z2) * nx) / area / length);
  m.direction.z = s * (-((x1 - x2) * ny + (y1 - y2) * nx) / area / length);
  m.direction.intensity = s * gap;
  return m;
}

Match matchToPlane(const Point& p, const pcl::KdTreeFLANN<Point>& tree, const MapCloud& map) {
  pcl::Indices index;
  std::vector<float> squared;
  if (tree.nearestKSearch(p, 5, index, squared) < 5 || !(squared[4] < 1.0)) return {};

  Eigen::Matrix<float, 5, 3> a;
  for (int j = 0; j < 5; ++j) a.row(j) << map[index[j]].x, map[index[j]].y, map[index[j]].z;
  const Eigen::Vector3f n = a.colPivHouseholderQr().solve(Eigen::Matrix<float, 5, 1>::Constant(-1));
  float pa = n(0), pb = n(1), pc = n(2), pd = 1;
  const float ps = std::sqrt(pa * pa + pb * pb + pc * pc);
  pa /= ps, pb /= ps, pc /= ps, pd /= ps;
  for (const int j : index)
    if (!(std::fabs(pa * map[j].x + pb * map[j].y + pc * map[j].z + pd) <= 0.2)) return {};

  const float gap = pa * p.x + pb * p.y + pc * p.z + pd;
  const float s = 1 - 0.9 * std::fabs(gap) / std::sqrt(std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z));
  if (!(s > 0.1)) return {};
  Match m;
  m.valid = 1;
  m.direction.x = s * pa;
  m.direction.y = s * pb;
  m.direction.z = s * pc;
  m.direction.intensity = s * gap;
  return m;
}

}  // namespace

Eigen::Affine3f Pose::transform() const { return pcl::getTransformation(x, y, z, roll, pitch, yaw); }

Pose Pose::from(const Eigen::Affine3f& transform) {
  Pose p;
  pcl::getTranslationAndEulerAngles(transform, p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
  return p;
}

struct MapOptimization::Impl {
  explicit Impl(const Config& c)
      : config(c), cornerGrid(voxelGrid(c.mappingCornerLeafSize)), surfaceGrid(voxelGrid(c.mappingSurfLeafSize)),
        poseGrid(voxelGrid(c.surroundingKeyframeDensity)) {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 1;
    graph = gtsam::ISAM2(params);
  }
  ~Impl() {
    try {
      withBigStack([&] { graph.clear(); });
    } catch (const std::exception&) {  // no thread: the graph is then deleted on this stack
    }
  }

  std::optional<MappingResult> add(const MappingInput& input) {
    if (keyframes.empty() && !input.imuAvailable) return std::nullopt;
    const double time = toSeconds(input.stampNs);
    if (lastTime && time - *lastTime < config.mappingProcessInterval) return std::nullopt;
    lastTime = time;

    const Eigen::Affine3f before = pose.transform();
    const bool first = keyframes.empty();
    guess(input);
    corners = thin(cornerGrid, input.features.corners);
    surfaces = thin(surfaceGrid, input.features.surfaces);
    degenerate = false;
    weakDirections = 0;
    bool matched = true;
    if (!first) {
      buildSubmap(time);
      if (int(corners->size()) > config.edgeFeatureMinValidNum && int(surfaces->size()) > config.surfFeatureMinValidNum)
        matchToSubmap();
      else
        matched = false;
    }
    if (!first) constrain(input);
    const Eigen::Affine3f after = pose.transform();

    MappingResult result;
    result.degenerate = degenerate;
    result.matched = matched;
    result.corners = int(corners->size()), result.surfaces = int(surfaces->size());
    result.weakDirections = weakDirections;
    result.isKeyframe = first || movedEnough();
    if (result.isKeyframe) {
      addKeyframe(input.stampNs);
      if (config.loopClosureEnableFlag) closeLoop(time);
    }
    result.pose = pose;

    if (first) {
      incremental = pose.transform();
      result.incremental = pose;
    } else {
      incremental = incremental * (before.inverse() * after);
      result.incremental = Pose::from(incremental);
      if (trustsTilt(input)) {
        result.incremental.roll = blendAngle(result.incremental.roll, input.imuRollPitchYaw.x(), 0.1);
        result.incremental.pitch = blendAngle(result.incremental.pitch, input.imuRollPitchYaw.y(), 0.1);
      }
    }
    return result;
  }

  // Starting point for scan matching: the previous pose moved by the IMU's prediction.
  void guess(const MappingInput& input) {
    Pose attitude;
    attitude.roll = input.imuRollPitchYaw.x();
    attitude.pitch = input.imuRollPitchYaw.y();
    attitude.yaw = input.imuRollPitchYaw.z();
    const Eigen::Affine3f imuNow = attitude.transform();
    if (keyframes.empty()) {
      pose = attitude;
      if (!config.useImuHeadingInitialization) pose.yaw = 0;
      lastImu = imuNow;
      return;
    }
    std::optional<Eigen::Affine3f> step;
    if (input.predicted) {
      const Eigen::Affine3f now = input.predicted->transform();
      if (lastPredicted) step = lastPredicted->inverse() * now;
      lastPredicted = now;
    }
    if (!step && input.imuAvailable) step = lastImu.inverse() * imuNow;  // rotation only
    if (step) pose = Pose::from(pose.transform() * *step);
    if (input.imuAvailable || input.predicted) lastImu = imuNow;
  }

  // Gathers the features of nearby and recent keyframes into one map to match against.
  void buildSubmap(double time) {
    pcl::KdTreeFLANN<Point> tree;
    tree.setInputCloud(positions);
    pcl::Indices index;
    std::vector<float> squared;
    const Point here = positions->back();
    tree.radiusSearch(here, config.surroundingKeyframeSearchRadius, index, squared);
    MapCloud nearby;
    for (const int i : index) nearby.push_back((*positions)[i]);
    MapCloud::Ptr chosen = thin(poseGrid, nearby);
    for (auto& p : *chosen) {
      tree.nearestKSearch(p, 1, index, squared);
      p.intensity = (*positions)[index[0]].intensity;
    }
    for (int i = int(positions->size()) - 1; i >= 0 && time - toSeconds(keyframes[i].stampNs) < 10.0; --i)
      chosen->push_back((*positions)[i]);

    std::vector<int> ids;
    for (const auto& p : *chosen)
      if (distance(p, here) <= config.surroundingKeyframeSearchRadius) ids.push_back(static_cast<int>(p.intensity));
    // Most scans add no keyframe: the same ones, where they were, give the same map and search trees.
    if (ids == inSubmap) return;

    MapCloud nearCorners, nearSurfaces;
    for (const int id : ids) {
      auto cached = inMap.find(id);
      if (cached == inMap.end()) {
        const Eigen::Affine3f t = keyframes[id].pose.transform();
        cached =
            inMap.emplace(id, std::pair(transformed(t, *keyframes[id].corners), transformed(t, *keyframes[id].surfaces))).first;
      }
      nearCorners += cached->second.first;
      nearSurfaces += cached->second.second;
    }
    mapCorners = thin(cornerGrid, nearCorners);
    mapSurfaces = thin(surfaceGrid, nearSurfaces);
    inSubmap = std::move(ids);
    if (!mapCorners->empty() && !mapSurfaces->empty()) {
      cornerTree.setInputCloud(mapCorners);
      surfaceTree.setInputCloud(mapSurfaces);
    }
    if (inMap.size() > 1000) forgetMoved();
  }

  // The cached clouds, and so the map made of them, are made again from the keyframes' positions as they are then.
  void forgetMoved() {
    inMap.clear();
    inSubmap.clear();
  }

  void matchToSubmap() {
    if (mapCorners->empty() || mapSurfaces->empty()) return;
    cv::Mat projection;  // removes steps in directions the surroundings do not constrain
    for (int i = 0; i < 30; ++i)
      if (improve(i == 0, projection)) break;
  }

  // One Gauss-Newton step. Returns true once converged.
  bool improve(bool firstStep, cv::Mat& projection) {
    const Eigen::Affine3f toMap = pose.transform();
    std::vector<Match> edge(corners->size()), plane(surfaces->size());
    const int nEdge = int(edge.size()), nPlane = int(plane.size());
#pragma omp parallel num_threads(std::max(1, config.numberOfCores))
    {
#pragma omp for
      for (int i = 0; i < nEdge; ++i) edge[i] = matchToEdge(transformed(toMap, (*corners)[i]), cornerTree, *mapCorners);
#pragma omp for
      for (int i = 0; i < nPlane; ++i) plane[i] = matchToPlane(transformed(toMap, (*surfaces)[i]), surfaceTree, *mapSurfaces);
    }
    std::vector<std::pair<const Point*, const Point*>> used;  // scan point, direction
    for (int i = 0; i < nEdge; ++i)
      if (edge[i].valid) used.emplace_back(&(*corners)[i], &edge[i].direction);
    for (int i = 0; i < nPlane; ++i)
      if (plane[i].valid) used.emplace_back(&(*surfaces)[i], &plane[i].direction);
    const int n = int(used.size());
    if (n < 10) return false;

    // The derivatives come from the original LOAM, which works in camera axes (x left, y up, z forward).
    const float srx = std::sin(pose.pitch), crx = std::cos(pose.pitch);
    const float sry = std::sin(pose.yaw), cry = std::cos(pose.yaw);
    const float srz = std::sin(pose.roll), crz = std::cos(pose.roll);
    cv::Mat a(n, 6, CV_32F), b(n, 1, CV_32F);
    for (int i = 0; i < n; ++i) {
      const float px = used[i].first->y, py = used[i].first->z, pz = used[i].first->x;
      const float cx = used[i].second->y, cy = used[i].second->z, cz = used[i].second->x;
      const float arx = (crx * sry * srz * px + crx * crz * sry * py - srx * sry * pz) * cx +
                        (-srx * srz * px - crz * srx * py - crx * pz) * cy +
                        (crx * cry * srz * px + crx * cry * crz * py - cry * srx * pz) * cz;
      const float ary = ((cry * srx * srz - crz * sry) * px + (sry * srz + cry * crz * srx) * py + crx * cry * pz) * cx +
                        ((-cry * crz - srx * sry * srz) * px + (cry * srz - crz * srx * sry) * py - crx * sry * pz) * cz;
      const float arz = ((crz * srx * sry - cry * srz) * px + (-cry * crz - srx * sry * srz) * py) * cx +
                        (crx * crz * px - crx * srz * py) * cy +
                        ((sry * srz + cry * crz * srx) * px + (crz * sry - cry * srx * srz) * py) * cz;
      float* row = a.ptr<float>(i);
      row[0] = arz, row[1] = arx, row[2] = ary, row[3] = cz, row[4] = cx, row[5] = cy;
      b.at<float>(i) = -used[i].second->intensity;
    }
    const cv::Mat at = a.t(), ata = at * a, atb = at * b;
    cv::Mat step;
    cv::solve(ata, atb, step, cv::DECOMP_QR);

    if (firstStep) {
      cv::Mat values, vectors;
      cv::eigen(ata, values, vectors);
      cv::Mat kept = vectors.clone();
      for (int i = 5; i >= 0 && values.at<float>(i) < 10; --i) {
        kept.row(i).setTo(0);
        degenerate = true;
        ++weakDirections;
      }
      if (degenerate) projection = vectors.inv() * kept;
    }
    // Upstream loses this projection after the first step, which freezes the pose there.
    if (degenerate) step = projection * step;

    const auto limited = [&](int i, float limit) { return std::clamp(step.at<float>(i), -limit, limit); };
    pose.roll += limited(0, 0.1f), pose.pitch += limited(1, 0.1f), pose.yaw += limited(2, 0.1f);
    pose.x += limited(3, 0.3f), pose.y += limited(4, 0.3f), pose.z += limited(5, 0.3f);
    const float turn = cv::norm(step.rowRange(0, 3)) * 180 / kPi, move = cv::norm(step.rowRange(3, 6)) * 100;
    return turn < 0.05 && move < 0.05;  // degrees, centimeters
  }

  // Near vertical, roll and yaw cannot be told apart.
  static bool trustsTilt(const MappingInput& input) { return input.imuAvailable && std::abs(input.imuRollPitchYaw.y()) < 1.4; }

  void constrain(const MappingInput& input) {
    if (trustsTilt(input)) {
      pose.roll = blendAngle(pose.roll, input.imuRollPitchYaw.x(), config.imuRPYWeight);
      pose.pitch = blendAngle(pose.pitch, input.imuRollPitchYaw.y(), config.imuRPYWeight);
    }
    pose.roll = std::clamp(pose.roll, -config.rotation_tollerance, config.rotation_tollerance);
    pose.pitch = std::clamp(pose.pitch, -config.rotation_tollerance, config.rotation_tollerance);
    pose.z = std::clamp(pose.z, -config.z_tollerance, config.z_tollerance);
  }

  bool movedEnough() const {
    const Pose d = Pose::from(keyframes.back().pose.transform().inverse() * pose.transform());
    const float angle = config.surroundingkeyframeAddingAngleThreshold;
    return std::abs(d.roll) >= angle || std::abs(d.pitch) >= angle || std::abs(d.yaw) >= angle ||
           std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z) >= config.surroundingkeyframeAddingDistThreshold;
  }

  void addKeyframe(std::int64_t stampNs) {
    const auto id = keyframes.size();
    const gtsam::Pose3 now = toGtsam(pose);
    gtsam::NonlinearFactorGraph factors;
    gtsam::Values values;
    if (id == 0) {
      // Only says where the path starts, as all else is relative. LIO-SAM leaves its position open by 10 km and its heading by
      // half a turn. Rounding errors outgrow that after some kilometers, and then GTSAM refuses to go on.
      factors.addPrior(gtsam::Key(0), now, matchNoise);
    } else {
      factors.add(gtsam::BetweenFactor<gtsam::Pose3>(id - 1, id, toGtsam(keyframes.back().pose).between(now), matchNoise));
    }
    values.insert(gtsam::Key(id), now);
    withBigStack([&] {
      graph.update(factors, values);
      graph.update();
      pose = fromGtsam(graph.calculateEstimate<gtsam::Pose3>(id));
    });

    keyframes.push_back({stampNs, pose, corners, surfaces});
    Point p;
    p.x = pose.x, p.y = pose.y, p.z = pose.z;
    p.intensity = static_cast<float>(id);
    positions->push_back(p);
  }

  // Looks for an earlier visit to this place and, if there was one, corrects the whole path.
  void closeLoop(double time) {
    if (lastLoopSearch && time - *lastLoopSearch < 1.0 / config.loopClosureFrequency) return;
    lastLoopSearch = time;
    const auto found = findLoop(keyframes, config);
    if (!found) return;
    const auto inMapFrame = [&](std::size_t i) {
      const auto t = keyframes[i].pose.transform();
      return transformed(t, *keyframes[i].corners) + transformed(t, *keyframes[i].surfaces);
    };
    MapCloud area;
    for (const auto i : found->beforeArea) area += inMapFrame(i);
    const auto fix = matchPlaces(inMapFrame(found->now), area, config);
    if (!fix) return;

    const gtsam::Pose3 now = toGtsam(Pose::from(*fix * keyframes[found->now].pose.transform()));
    tie(found->now, found->before, now.between(toGtsam(keyframes[found->before].pose)), matchNoise);
  }

  // Adds what is known of `before` as seen from `now`, and corrects the whole path.
  void tie(std::size_t now, std::size_t before, const gtsam::Pose3& between, const gtsam::SharedNoiseModel& noise) {
    gtsam::NonlinearFactorGraph factors;
    factors.add(gtsam::BetweenFactor<gtsam::Pose3>(now, before, between, noise));
    gtsam::Values all;
    withBigStack([&] {
      graph.update(factors);
      for (int i = 0; i < 6; ++i) graph.update();
      all = graph.calculateEstimate();
    });
    moveTo(all);
    loops.push_back({now, before});
  }

  void moveTo(const gtsam::Values& all) {
    for (std::size_t i = 0; i < keyframes.size(); ++i) {
      keyframes[i].pose = fromGtsam(all.at<gtsam::Pose3>(i));
      auto& p = (*positions)[i];
      p.x = keyframes[i].pose.x, p.y = keyframes[i].pose.y, p.z = keyframes[i].pose.z;
    }
    pose = keyframes.back().pose;
    forgetMoved();
  }

  std::vector<double> holdToGps(const std::vector<GpsPlace>& places) {
    gtsam::NonlinearFactorGraph factors;
    for (const auto& p : places) {
      factors.add(
          gtsam::GPSFactor(p.keyframe, gtsam::Point3(p.at), gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(p.sigma))));
    }
    gtsam::Values all;
    withBigStack([&] {
      graph.update(factors);
      for (int i = 0; i < 10; ++i) graph.update();
      all = graph.calculateEstimate();
    });
    moveTo(all);
    std::vector<double> off;
    for (const auto& p : places) {
      const Pose& k = keyframes[p.keyframe].pose;
      off.push_back(std::hypot((k.x - p.at.x()) / p.sigma.x(), (k.y - p.at.y()) / p.sigma.y()));
    }
    return off;
  }

  // Which keyframes make up the start and the end of the path.
  struct Ends {
    std::size_t startEnds, endStarts;
  };
  float apart(std::size_t a, std::size_t b) const { return distance((*positions)[a], (*positions)[b]); }
  std::optional<Ends> ends() const {
    constexpr double kArea = 25;  // meters of path that make up the start
    if (keyframes.size() < 3) return std::nullopt;
    const std::size_t last = keyframes.size() - 1;
    const auto old = [&](std::size_t i) {
      return toSeconds(keyframes[last].stampNs) - toSeconds(keyframes[i].stampNs) > config.historyKeyframeSearchTimeDiff;
    };
    if (!old(0)) return std::nullopt;
    Ends e{0, last};
    for (double way = 0; old(e.startEnds + 1) && (way += apart(e.startEnds, e.startEnds + 1)) < kArea;) ++e.startEnds;
    for (double way = 0; e.endStarts > e.startEnds + 1 && (way += apart(e.endStarts, e.endStarts - 1)) < kArea;) --e.endStarts;
    return e;
  }

  struct EndMatch {
    PlaceMatch match;
    std::size_t from;  // the keyframe near the end whose scan matched
    bool fromStart;    // found only by supposing that the end is at the start
  };
  std::optional<EndMatch> matchEnds(const Ends& e) const {
    constexpr float kEnd = 5;  // meters of path to try scans from
    const std::size_t last = keyframes.size() - 1;
    const auto inMapFrame = [&](std::size_t i) {
      const auto t = keyframes[i].pose.transform();
      return transformed(t, *keyframes[i].corners) + transformed(t, *keyframes[i].surfaces);
    };
    MapCloud area;
    for (std::size_t i = 0; i <= e.startEnds; ++i) area += inMapFrame(i);
    const Eigen::Vector3f start = (*positions)[0].getVector3fMap(), end = (*positions)[last].getVector3fMap();
    std::optional<EndMatch> best;
    // Drift may be too large to match from where the end seems to be, so also try from the start itself.
    for (const bool fromStart : {false, true})
      for (std::size_t i = last, used = last; i > e.startEnds && ((*positions)[i].getVector3fMap() - end).norm() <= kEnd; --i) {
        if (best && best->match.clear) break;
        if (i != last && apart(i, used) < 1) continue;
        used = i;
        const Eigen::Affine3f guess(Eigen::Translation3f{fromStart ? Eigen::Vector3f(start - end) : Eigen::Vector3f(0, 0, 0)});
        auto found = matchKnownPlace(transformed(guess, inMapFrame(i)), area, config);
        if (!found || (best && !found->clear && found->share <= best->match.share)) continue;
        found->fix = found->fix * guess;
        best = EndMatch{*found, i, fromStart};
      }
    return best;
  }

  Misclosure misclosure() const {
    Misclosure out;
    for (std::size_t i = 1; i < keyframes.size(); ++i) out.length += apart(i - 1, i);
    const auto e = ends();
    if (!e) {
      out.how = Misclosure::TooShort;
      return out;
    }
    const Eigen::Vector3f start = (*positions)[0].getVector3fMap(), end = positions->back().getVector3fMap();
    out.how = Misclosure::NoMatch;
    out.error = (end - start).cast<double>();
    const auto found = matchEnds(*e);
    if (!found) return out;
    const Eigen::Vector3d error = (end - found->match.fix * end).cast<double>();
    // The recording may not end at its start at all, but somewhere that looks like it. The error is then far beyond any drift.
    if (error.norm() > std::max(3.0, 0.1 * out.length)) return out;
    if (found->fromStart && !found->match.clear) return out;
    out.how = found->match.clear ? Misclosure::ClearMatch : Misclosure::WeakMatch;
    out.error = error;
    return out;
  }

  void distribute(const Eigen::Vector3d& error) {
    std::vector<double> traveled{0};
    for (std::size_t i = 1; i < keyframes.size(); ++i) traveled.push_back(traveled.back() + apart(i - 1, i));
    if (!(traveled.back() > 0)) return;
    for (std::size_t i = 0; i < keyframes.size(); ++i) {
      const Eigen::Vector3d share = error * (traveled[i] / traveled.back());
      Pose& p = keyframes[i].pose;
      p.x = float(p.x - share.x()), p.y = float(p.y - share.y()), p.z = float(p.z - share.z());
      auto& q = (*positions)[i];
      q.x = p.x, q.y = p.y, q.z = p.z;
    }
    pose = keyframes.back().pose;
    forgetMoved();
  }

  ForcedClosure forceClosure() {
    using gtsam::noiseModel::Diagonal;
    const auto e = ends();
    if (!e) return {ForcedClosure::TooShort, 0};
    const std::size_t last = keyframes.size() - 1, startEnds = e->startEnds;
    for (const auto& l : loops)
      if (l.before <= startEnds && l.now >= e->endStarts) return {ForcedClosure::AlreadyClosed, 0};
    const auto best = matchEnds(*e);
    const Eigen::Vector3f end = (*positions)[last].getVector3fMap();

    // Much firmer than the steps along the path: a single link as loose as those leaves 1/(steps + 1) of the gap open.
    const auto firm = [](double turn) {
      return Diagonal::Sigmas((gtsam::Vector(6) << turn, turn, turn, 1e-3, 1e-3, 1e-3).finished());
    };
    ForcedClosure out;
    if (best) {
      out.how = best->match.clear ? ForcedClosure::ClearMatch : ForcedClosure::WeakMatch;
      const gtsam::Pose3 now = toGtsam(Pose::from(best->match.fix * keyframes[best->from].pose.transform()));
      // Tie it to the nearest of the old positions.
      std::size_t to = 0;
      const auto away = [&](std::size_t i) { return (toGtsam(keyframes[i].pose).translation() - now.translation()).norm(); };
      for (std::size_t i = 1; i <= startEnds; ++i)
        if (away(i) < away(to)) to = i;
      tie(best->from, to, now.between(toGtsam(keyframes[to].pose)), firm(1e-4));
    } else {
      out.how = ForcedClosure::PositionOnly;
      const gtsam::Pose3 now = toGtsam(keyframes[last].pose), first = toGtsam(keyframes[0].pose);
      tie(last, 0, gtsam::Pose3(now.rotation().between(first.rotation()), gtsam::Point3(0, 0, 0)),
          firm(10));  // says nothing of turning
    }
    out.moved = ((*positions)[last].getVector3fMap() - end).norm();
    return out;
  }

  Config config;
  pcl::VoxelGrid<Point> cornerGrid, surfaceGrid, poseGrid;
  gtsam::ISAM2 graph;  // calls itself once per keyframe when it is corrected or deleted: use it in withBigStack()
  // Trust in one match between scans, whether of neighbors or of a revisited place: 1 mrad, 1 cm.
  const gtsam::SharedNoiseModel matchNoise =
      gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4).finished());

  std::vector<Keyframe> keyframes;
  std::vector<Loop> loops;
  MapCloud::Ptr positions{new MapCloud};                         // keyframe positions, with the keyframe number as intensity
  std::unordered_map<int, std::pair<MapCloud, MapCloud>> inMap;  // keyframe features moved into the map
  std::vector<int> inSubmap;                                     // the keyframes that mapCorners and mapSurfaces are made of

  std::optional<double> lastTime, lastLoopSearch;
  Pose pose;
  int weakDirections = 0;
  bool degenerate = false;
  Eigen::Affine3f incremental = Eigen::Affine3f::Identity(), lastImu = Eigen::Affine3f::Identity();
  std::optional<Eigen::Affine3f> lastPredicted;

  MapCloud::Ptr corners, surfaces, mapCorners, mapSurfaces;
  pcl::KdTreeFLANN<Point> cornerTree, surfaceTree;
};

MapOptimization::MapOptimization(const Config& config) : impl_(std::make_unique<Impl>(config)) {}
MapOptimization::~MapOptimization() = default;
std::vector<double> MapOptimization::holdToGps(const std::vector<GpsPlace>& places) { return impl_->holdToGps(places); }
std::optional<MappingResult> MapOptimization::add(const MappingInput& input) { return impl_->add(input); }
const std::vector<Keyframe>& MapOptimization::keyframes() const { return impl_->keyframes; }
const std::vector<Loop>& MapOptimization::loops() const { return impl_->loops; }
Misclosure MapOptimization::misclosure() const { return impl_->misclosure(); }
void MapOptimization::distribute(const Eigen::Vector3d& misclosure) { impl_->distribute(misclosure); }
ForcedClosure MapOptimization::forceClosure() { return impl_->forceClosure(); }

std::string describe(const ForcedClosure& c, const LengthUnit& unit) {
  char moved[80];
  std::snprintf(moved, sizeof moved, " The end moved %.2f %s.", c.moved / unit.meters, unit.label);
  switch (c.how) {
    case ForcedClosure::NotAsked: return "";
    case ForcedClosure::TooShort: return "Closure not forced: the recording is too short.";
    case ForcedClosure::AlreadyClosed: return "Closure not forced: the end was already matched to the start.";
    case ForcedClosure::ClearMatch: return std::string("Closure forced: the scans match clearly.") + moved;
    case ForcedClosure::WeakMatch: return std::string("Closure forced on a weak match: check the map near the start.") + moved;
    case ForcedClosure::PositionOnly:
      return std::string(
                 "Closure forced by position only, because the scans do not match: check that the recording ends where it started.") +
             moved;
  }
  return "";
}

MapCloud MapOptimization::globalMap() const {
  MapCloud map;
  for (const auto& k : impl_->keyframes) map += transformed(k.pose.transform(), *k.corners);
  for (const auto& k : impl_->keyframes) map += transformed(k.pose.transform(), *k.surfaces);
  return map;
}

}  // namespace lio_sam_offline
