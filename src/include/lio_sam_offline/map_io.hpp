#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "lio_sam_offline/slam_log.hpp"
#include "lio_sam_offline/audit.hpp"
#include "lio_sam_offline/landmarks.hpp"
#include "lio_sam_offline/misclosure.hpp"
#include "lio_sam_offline/units.hpp"

namespace lio_sam_offline {

using MapCloud = pcl::PointCloud<pcl::PointXYZI>;

struct TrajectoryPoint {
  double time;  // seconds
  Eigen::Vector3d position;
  Eigen::Vector3d rollPitchYaw = Eigen::Vector3d::Zero();
  // Recording time exactly. 0 if unknown, as in maps saved before this was kept: `time` is only good to
  // about 240 ns at today's dates.
  std::int64_t timeNs = 0;
  Eigen::Isometry3d transform() const;  // sensor to map
};
Eigen::Vector3d rollPitchYawOf(const Eigen::Matrix3d& rotation);  // the angles that transform() takes

// Where the sensor was at a scan that did not become a keyframe, or did. Relative to the keyframe before it, so that it
// follows whatever moves the path.
struct ScanPose {
  std::int64_t timeNs;
  std::uint32_t after;     // the last keyframe before this scan
  Eigen::Isometry3d pose;  // sensor to that keyframe
};

// One standard deviation of a keyframe's position (x, y, z in metres) and roll, pitch and yaw (radians).
struct PathAccuracy {
  Eigen::Vector3d position, attitude;
};

struct KeyframeSize {
  std::uint32_t corners, surfaces;
};

// A landmark as it was when it helped to shape or place the path.
struct ShapingPoint {
  std::string name;
  std::optional<Eigen::Vector3d> surveyed;
  bool hasHeight = false;  // and it counted
};

// That the map was localized, see plugins/localize. It stays, whatever is done to the map afterwards.
struct LocalizeRecord {
  int times = 1;
  double turn = 0;   // radians, of all of them together
  double scale = 1;  // horizontal, of all of them together: points made from the recording again need it
};

// What has shaped or placed the path, which the path itself does not show.
struct PathHistory {
  bool corrected = false;                // bent to a reference trajectory
  bool placed = false;                   // the coordinates are still those of that reference
  std::vector<ShapingPoint> placedBy;    // the survey coordinates come from these control points
  std::vector<ShapingPoint> levelledBy;  // only the heights do, from an Adjust that left x and y alone
  std::vector<ShapingPoint> landmarks;   // bent the path that Adjust starts from, so adjusting again does not undo it
  std::vector<ShapingPoint> lastAdjust;  // used by the last Adjust
  bool edited = false;                   // by hand
  std::vector<ShapingPoint> editedAt;    // surveyed points that were placed where the path was edited, when it was
  bool movedWhole = false;               // since the last change of its shape, it was moved onto control: see moveToControl()
  std::optional<LocalizeRecord> localized;
  // What had shaped or placed the path when it was localized, and what localized it, in the coordinates of before and after.
  // Nothing clears it: none of these points can ever check the map.
  std::vector<ShapingPoint> localizedFrom;
};

// How rebuildMap() last made the points from the recording again.
struct RebuildRecord {
  double spacing = 0;        // metres: one point was kept in each cube with sides this long. 0: every point
  bool everyScan = true;     // or the keyframes only
  std::size_t scans = 0;     // whose points were used
  std::size_t missing = 0;   // that have a place on the path, but could not be read
  bool pathChanged = false;  // the path has been bent since: see noteBent()
};

// Two keyframes that loop closure matched to each other.
struct LoopLink {
  std::size_t now, before;
};

struct LasInfo;  // see las_read.hpp

struct Map {
  MapCloud::Ptr cloud;                      // all keyframes' corners in order, then all their surfaces
  std::vector<TrajectoryPoint> trajectory;  // one per keyframe; empty when opened from a single file
  std::vector<KeyframeSize> sizes;          // one per keyframe, or empty if unknown
  std::vector<Landmark> landmarks;
  // If set, the map is in survey coordinates minus this. Keeps large coordinates precise.
  std::optional<Eigen::Vector3d> origin;
  int epsg = 0;                 // the coordinate system, or 0 if unknown. Without `origin`: that of the control points
  Units units = Units::System;  // for people and other programs; everything here is in metres
  // The path before Adjust bent it, in the same coordinates. Adjust starts from it again, so that correcting a
  // control point leaves no trace of the mistake. Empty if not adjusted, or if the path was edited since.
  std::vector<TrajectoryPoint> unadjusted;
  // Every scan after the first keyframe, in order; those that became keyframes as well. Empty in older maps.
  std::vector<ScanPose> scans;
  // One per keyframe, estimated by adjust(). A height of 0 is unknown. All empty if not adjusted, or if the path was edited
  // since.
  std::vector<PathAccuracy> accuracy;
  PathHistory history;
  std::optional<RebuildRecord> rebuilt;  // empty if not, or by a version that did not record it
  Misclosure misclosure;                 // of the run that made the map; stays as it was measured, whatever is done to the map
  std::vector<LoopLink> loops;           // of that run. Empty in older maps
  std::optional<SlamLog> slam;           // warnings of that run. Not set in older maps
  AuditTrail audit;                      // what was done up to now. Whoever changes the map adds to it: see record()
  // Set if this is a LAS or LAZ file that was opened: it has no path, and is only for looking at and measuring.
  std::shared_ptr<const LasInfo> las;
};

// Survey coordinates minus this stay small enough for the map's 32-bit positions.
Eigen::Vector3d chooseOrigin(const Eigen::Vector3d& nearby);

// Opens a map folder (GlobalMap.pcd, plus the other files saveMap() writes if present) or a
// .pcd/.ply file. Throws std::runtime_error if it cannot be read or holds no points.
Map openMap(const std::string& path);
// Everything of a map folder but its points: `cloud` stays empty. Quick, and enough for exporting and comparing the path.
Map openPath(const std::string& folder);

// Writes a map folder. `dir` must be new or empty: existing results are never overwritten. Returns the audit trail with the step
// for this, which has the hashes of all files.
AuditTrail saveMap(const Map& map, const std::string& dir);

// Saves over the map in `dir`, whose files move to the subfolder previous-version, in place of those there. Other files stay.
// If anything fails, the map in `dir` is as it was. A new or empty folder is used as by saveMap().
AuditTrail replaceMap(const Map& map, const std::string& dir);

// The files that saveMap() can write, without the audit trail.
const std::vector<std::string>& mapFiles();

// Throws std::runtime_error unless `dir` could be used by saveMap(). Lets callers fail early.
void checkOutputFolder(const std::string& dir);

// The keyframes, as writeTrack() in plugins/trajectory writes them: for .csv time,x,y,z,roll,pitch,yaw in full coordinates and
// the map's units, then latitude,longitude if the coordinate system is known, then the accuracy if that is.
void exportTrajectory(const Map& map, const std::string& path);

// Writes binary .pcd or .ply, chosen by extension. An existing file is replaced only once the
// new one is complete. Throws std::runtime_error on failure.
void exportCloud(const MapCloud& cloud, const std::string& path);

}  // namespace lio_sam_offline
