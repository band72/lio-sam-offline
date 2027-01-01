#include "merge.hpp"

#include "map_unit.hpp"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "lio_sam_offline/landmarks.hpp"

namespace lio_sam_offline {

namespace {

constexpr std::size_t kFewest = 200;  // thinned points that the two must share

MapCloud::Ptr thinned(const MapCloud& cloud) {
  MapCloud::Ptr out(new MapCloud);
  pcl::VoxelGrid<pcl::PointXYZI> grid;
  grid.setLeafSize(0.25f, 0.25f, 0.25f);
  grid.setInputCloud(cloud.makeShared());
  grid.filter(*out);
  return out;
}

// Turn about the vertical, and shift: both maps are level.
Eigen::Isometry3d fromMarks(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& pairs) {
  Eigen::Vector3d from = Eigen::Vector3d::Zero(), to = from;
  for (const auto& [b, a] : pairs) from += b / double(pairs.size()), to += a / double(pairs.size());
  double dot = 0, cross = 0;
  for (const auto& [b, a] : pairs) {
    const Eigen::Vector3d p = b - from, q = a - to;
    dot += p.x() * q.x() + p.y() * q.y(), cross += p.x() * q.y() - p.y() * q.x();
  }
  return Eigen::Translation3d(to) * Eigen::AngleAxisd(std::atan2(cross, dot), Eigen::Vector3d::UnitZ()) *
         Eigen::Translation3d(-from);
}

// The same name must not stand for two surveyed places.
void checkSurveys(const Map& a, const Map& b) {
  if (a.epsg && b.epsg && a.epsg != b.epsg)
    throw std::runtime_error("the two maps are in different coordinate systems: EPSG:" + std::to_string(a.epsg) +
                             " and EPSG:" + std::to_string(b.epsg));
  for (const auto& m : b.landmarks)
    for (const auto& k : a.landmarks) {
      if (m.name != k.name || !m.surveyed || !k.surveyed) continue;
      Eigen::Vector3d off = *m.surveyed - *k.surveyed;
      if (!m.hasHeight || !k.hasHeight) off.z() = 0;
      if (off.norm() > 0.01)
        throw std::runtime_error("the two maps have different surveyed coordinates for " + m.name + ": rename one of them");
    }
}

Eigen::Isometry3d roughly(const Map& a, const Map& b) {
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> pairs;
  for (const auto& m : b.landmarks)
    for (const auto& k : a.landmarks)
      if (m.name == k.name && !m.seen.empty() && !k.seen.empty())
        pairs.emplace_back(positionOf(b, m.seen[0]), positionOf(a, k.seen[0]));
  if (pairs.size() >= 2) return fromMarks(pairs);
  if (a.origin && b.origin) return Eigen::Isometry3d(Eigen::Translation3d(*b.origin - *a.origin));
  throw std::runtime_error(
      "nothing says where the second map is: mark at least two places in both under the same names, or georeference both");
}

}  // namespace

Merged mergeMaps(const Map& a, const Map& b) {
  for (const Map* m : {&a, &b})
    if (!m->cloud || m->trajectory.empty() || m->sizes.size() != m->trajectory.size())
      throw std::runtime_error("both maps need their path and the position each point was seen from");
  checkSurveys(a, b);
  Eigen::Isometry3d place = roughly(a, b);

  const MapCloud::Ptr target = thinned(*a.cloud), source = thinned(*b.cloud);
  for (const double reach : {1.5, 0.5, 0.25}) {
    MapCloud::Ptr moved(new MapCloud);
    pcl::transformPointCloud(*source, *moved, place.matrix().cast<float>());
    pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
    icp.setInputSource(moved);
    icp.setInputTarget(target);
    icp.setMaxCorrespondenceDistance(reach);
    icp.setMaximumIterations(60);
    icp.setTransformationEpsilon(1e-8);
    MapCloud fitted;
    icp.align(fitted);
    if (!icp.hasConverged()) break;
    place = Eigen::Isometry3d(icp.getFinalTransformation().cast<double>()) * place;
  }

  Merged out;
  // Measured between points as they were recorded: thinning moves them.
  pcl::KdTreeFLANN<pcl::PointXYZI> tree;
  tree.setInputCloud(a.cloud);
  std::vector<int> index(1);
  std::vector<float> squared(1);
  double sum = 0;
  const std::size_t stride = std::max<std::size_t>(1, b.cloud->size() / 100000);
  for (std::size_t i = 0; i < b.cloud->size(); i += stride) {
    pcl::PointXYZI q = (*b.cloud)[i];
    q.getVector3fMap() = (place * q.getVector3fMap().cast<double>()).cast<float>();
    if (tree.nearestKSearch(q, 1, index, squared) && squared[0] < 0.25f * 0.25f) ++out.overlap, sum += squared[0];
  }
  if (out.overlap < kFewest)
    throw std::runtime_error("the two maps do not overlap where they were placed, so the second cannot be fitted to the first");
  out.rms = std::sqrt(sum / double(out.overlap));

  Map& map = out.map;
  map = a;
  // The path is read in the order of time: a second drive made earlier is counted on from the first.
  const double later = a.trajectory.back().time + 60 - b.trajectory.front().time;
  const double add = b.trajectory.front().time > a.trajectory.back().time ? 0 : later;
  const std::size_t positions = a.trajectory.size();
  const Eigen::Matrix3d turn = place.linear();
  for (TrajectoryPoint t : b.trajectory) {
    const Eigen::Matrix3d r = turn * t.transform().linear();
    t.position = place * t.position;
    t.rollPitchYaw = rollPitchYawOf(r);
    t.time += add;
    if (t.timeNs) t.timeNs += std::int64_t(add * 1e9);
    map.trajectory.push_back(t);
  }
  // Corners of all positions first, then their surfaces, as the map folder keeps them.
  map.cloud.reset(new MapCloud);
  for (int part = 0; part < 2; ++part)
    for (const Map* m : {&a, &b}) {
      std::size_t at = 0;
      if (part)
        for (const auto& s : m->sizes) at += s.corners;
      for (const auto& s : m->sizes)
        for (std::size_t n = part ? s.surfaces : s.corners; n > 0; --n, ++at) {
          pcl::PointXYZI p = (*m->cloud)[at];
          if (m == &b) p.getVector3fMap() = (place * p.getVector3fMap().cast<double>()).cast<float>();
          map.cloud->push_back(p);
        }
    }
  map.sizes.insert(map.sizes.end(), b.sizes.begin(), b.sizes.end());
  for (ScanPose s : b.scans) {
    s.after += std::uint32_t(positions), s.timeNs += std::int64_t(add * 1e9);
    map.scans.push_back(s);
  }
  for (const auto& l : b.loops) map.loops.push_back({l.now + positions, l.before + positions});
  for (Landmark l : b.landmarks) {
    for (auto& s : l.seen) s.keyframe += positions;
    const auto same = std::find_if(map.landmarks.begin(), map.landmarks.end(), [&](const auto& k) { return k.name == l.name; });
    l.used = false;
    if (same == map.landmarks.end()) {
      map.landmarks.push_back(l);
      continue;
    }
    same->seen.insert(same->seen.end(), l.seen.begin(), l.seen.end());
    same->used = false;
    if (l.surveyed && (!same->surveyed || (l.hasHeight && !same->hasHeight))) {
      same->surveyed = l.surveyed, same->hasHeight = l.hasHeight, same->check = l.check;
      same->horizontal = l.horizontal, same->vertical = l.vertical;
    }
  }
  // The unit follows the control: the first map's, or else the second's.
  if (!hasControl(a) && hasControl(b))
    map.units = b.units;
  else if (!hasControl(a) && !a.epsg && b.epsg)
    map.units = unitsOfSystem(b.epsg);
  if (!map.epsg) map.epsg = b.epsg;
  // What was said of one run does not hold of both.
  map.unadjusted.clear(), map.accuracy.clear();
  map.misclosure = {}, map.slam.reset(), map.rebuilt.reset();
  return out;
}

}  // namespace lio_sam_offline
