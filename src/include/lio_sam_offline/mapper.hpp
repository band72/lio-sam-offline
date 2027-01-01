#pragma once
#include <deque>
#include <functional>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/image_projection.hpp"
#include "lio_sam_offline/imu.hpp"
#include "lio_sam_offline/imu_preintegration.hpp"
#include "lio_sam_offline/map_optimization.hpp"
#include "lio_sam_offline/slam_log.hpp"

namespace lio_sam_offline {

// The whole pipeline. Feed it sensor data in recorded order, then call finish().
// Work happens in a fixed order that depends only on the data, so results are repeatable.
class Mapper {
 public:
  explicit Mapper(const Config& config);

  void addImu(const ImuSample& raw);
  void addScan(LidarScan scan);
  // Kept if gpsFactors is set; finish() then holds the path to them.
  void addGnss(const GnssFix& fix) {
    if (config_.gpsFactors) fixes_.push_back(fix);
  }
  // Handles scans still waiting for IMU data, then measures the misclosure and applies loopClosureForce or
  // misclosureDistribute. Not `complete`: the recording was not read to its end, so there is no closure.
  void finish(bool complete = true);

  const std::vector<Keyframe>& keyframes() const { return map_.keyframes(); }
  const std::vector<Loop>& loops() const { return map_.loops(); }
  Units units() const { return config_.units; }
  const ForcedClosure& forcedClosure() const { return forced_; }
  const Misclosure& misclosure() const { return misclosure_; }
  const std::vector<ScanPose>& scans() const { return scans_; }
  MapCloud globalMap() const { return map_.globalMap(); }
  std::size_t mapped() const { return mapped_; }
  std::size_t skipped() const { return skipped_; }  // for example, scans without IMU data around them
  const SlamLog& slamLog() const { return log_; }
  void setRecording(const std::string& name) { log_.recording = name; }

 private:
  void processReady();
  void process(const LidarScan& scan, std::size_t number);
  void holdToGps();
  std::vector<GnssFix> fixes_;
  void noteScan(SlamEvent::Kind kind, std::int64_t stampNs, std::size_t number, std::string detail);

  Config config_;
  ImuPreparer prepare_;
  ImageProjection projection_;
  ImuPreintegration preintegration_;
  MapOptimization map_;
  std::deque<std::pair<std::size_t, LidarScan>> waiting_;  // with their numbers
  std::size_t read_ = 0;
  SlamLog log_;
  std::int64_t lastImuNs_ = INT64_MIN;
  ForcedClosure forced_;
  Misclosure misclosure_;
  std::vector<ScanPose> scans_;
  std::size_t mapped_ = 0, skipped_ = 0;
};

struct RunProgress {
  std::size_t scansRead = 0, scansTotal = 0;  // total is 0 if the bag does not say
  const Mapper& mapper;
  std::int64_t stampNs = 0;  // recording time of the last scan read
};

// Maps a whole bag. `onProgress` (optional) is called after each scan is read; returning false stops
// early, keeping the map so far.
void mapBag(const std::string& bag, const Config& config, Mapper& mapper,
            const std::function<bool(const RunProgress&)>& onProgress);

// The result so far as a map. Throws std::runtime_error if no scan could be mapped.
Map toMap(const Mapper& mapper);

// An evenly thinned copy of the map so far, of about `maxPoints` points at most. Quick enough to
// call while mapping.
MapCloud::Ptr previewCloud(const Mapper& mapper, std::size_t maxPoints);

// Saves the result as a map folder; see saveMap().
void saveMapFolder(const std::string& dir, const Mapper& mapper);

}  // namespace lio_sam_offline
