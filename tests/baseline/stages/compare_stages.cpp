// usage: compare_stages BAG PARAMS.yaml SCANS
// Runs our pipeline on the first SCANS scans and gives LIO-SAM-V2's code the same input at every
// stage, so differences do not build up. Prints how far each stage's output is from ours.
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>

#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/imu.hpp"
#include "lio_sam_offline/imu_preintegration.hpp"
#include "lio_sam_offline/map_optimization.hpp"
#include "upstream.hpp"

using namespace lio_sam_offline;

namespace {

std::vector<upstream::Point> points(const MapCloud& cloud) {
  std::vector<upstream::Point> out;
  for (const auto& p : cloud) out.push_back({p.x, p.y, p.z, p.intensity});
  return out;
}
upstream::Pose pose(const Pose& p) { return {p.roll, p.pitch, p.yaw, p.x, p.y, p.z}; }
double distance(const Pose& a, const upstream::Pose& b) { return std::hypot(a.x - b[3], a.y - b[4], a.z - b[5]); }

struct Differences {
  std::vector<double> all;
  void print(const char* name) {
    std::sort(all.begin(), all.end());
    if (all.empty()) return void(std::printf("%s: nothing compared\n", name));
    std::printf("%s: %zu compared; metres apart: median %.2g, 99%% %.2g, max %.2g\n", name, all.size(), all[all.size() / 2],
                all[all.size() * 99 / 100], all.back());
  }
};

Config withoutLoops(Config c) {  // upstream's are switched off too: they depend on the clock
  c.loopClosureEnableFlag = false;
  return c;
}

struct Comparison {
  Comparison(const std::string& params)
      : config(withoutLoops(loadConfig(params))), projection(config), preintegration(config), map(config), upFront(params),
        upMap(params), upImu(params) {}

  Config config;
  ImageProjection projection;
  ImuPreintegration preintegration;
  MapOptimization map;
  upstream::Front upFront;
  upstream::Mapping upMap;
  upstream::Preintegration upImu;

  Differences clouds, matches, predictions;
  std::size_t scans = 0, disagreements = 0, corners = 0, upCorners = 0, surfaces = 0, upSurfaces = 0;
  std::size_t adopted = 0;
  std::int64_t lastImuNs = 0;
  Pose current;

  void addImu(const ImuSample& s) {
    const upstream::RawImu raw{s.stampNs,
                               {s.orientation.x(), s.orientation.y(), s.orientation.z(), s.orientation.w()},
                               {s.angularVelocity.x(), s.angularVelocity.y(), s.angularVelocity.z()},
                               {s.linearAcceleration.x(), s.linearAcceleration.y(), s.linearAcceleration.z()}};
    upFront.addImu(raw);
    upImu.addImu(raw);
    const ImuSample turned = toLidarFrame(s, config);
    projection.addImu(turned);
    preintegration.addImu(turned);
    lastImuNs = s.stampNs;
  }

  void addScan(const LidarScan& scan) {
    ++scans;
    std::vector<upstream::RawPoint> raw;
    for (const auto& p : scan.points) raw.push_back({p.x, p.y, p.z, p.intensity, p.ring, p.time});
    upstream::FrontOutput up;
    const bool upAccepted = upFront.process(scan.stampNs, raw, up);
    const auto projected = projection.project(scan);
    disagreements += upAccepted != projected.has_value();
    if (!projected) return;
    MappingInput in{scan.stampNs, extractFeatures(*projected, config), projected->imuAvailable, projected->imuRollPitchYaw,
                    preintegration.predict(scan.stampNs)};
    if (upAccepted) {
      const auto cloud = points(projected->cloud);
      if (cloud.size() != up.cloud.size())
        ++disagreements;
      else {
        double worst = 0;
        for (std::size_t i = 0; i < cloud.size(); ++i)
          for (int k = 0; k < 3; ++k) worst = std::max(worst, double(std::abs(cloud[i][k] - up.cloud[i][k])));
        clouds.all.push_back(worst);
      }
      corners += in.features.corners.size(), upCorners += up.corners.size();
      surfaces += in.features.surfaces.size(), upSurfaces += up.surfaces.size();
    }
    compareMapping(in);
  }

  void compareMapping(const MappingInput& in) {
    const auto& keyframes = map.keyframes();
    if (!keyframes.empty()) {
      std::vector<upstream::MapKeyframe> added;
      std::vector<upstream::Pose> all;
      for (std::size_t i = adopted; i < keyframes.size(); ++i)
        added.push_back({pose(keyframes[i].pose), points(*keyframes[i].corners), points(*keyframes[i].surfaces)});
      for (const auto& k : keyframes) all.push_back(pose(k.pose));
      upMap.adopt(added, all, pose(current));
      adopted = keyframes.size();
    }
    const auto& a = in.imuRollPitchYaw;
    const auto up = upMap.process({in.stampNs,
                                   in.imuAvailable,
                                   in.predicted.has_value(),
                                   {a.x(), a.y(), a.z()},
                                   in.predicted ? pose(*in.predicted) : upstream::Pose{},
                                   points(in.features.corners),
                                   points(in.features.surfaces)});
    const bool first = map.keyframes().empty();
    const auto result = map.add(in);
    if (!result) return;
    current = result->pose;
    if (!first) matches.all.push_back(distance(result->pose, up));
    if (upMap.keyframes() != map.keyframes().size())
      throw std::runtime_error("keyframes differ at scan " + std::to_string(scans));

    preintegration.correct(in.stampNs, result->incremental, false);
    upImu.correct(in.stampNs, pose(result->incremental));
    const auto predicted = preintegration.predict(lastImuNs);
    disagreements += predicted.has_value() != upImu.ready();
    if (predicted && upImu.ready()) predictions.all.push_back(distance(*predicted, upImu.latest()));
  }
};

}  // namespace

int main(int argc, char** argv) {
  if (argc != 4) return std::fprintf(stderr, "usage: compare_stages BAG PARAMS.yaml SCANS\n"), 2;
  int status = 0;
  try {
    Comparison c(argv[2]);
    const std::size_t limit = std::stoul(argv[3]);
    std::deque<LidarScan> waiting;
    struct Done {};
    BagHandlers handlers;
    handlers.lidarTopic = c.config.pointCloudTopic;
    handlers.imuTopic = c.config.imuTopic;
    handlers.onLidar = [&](const LidarScan& s) { waiting.push_back(s); };
    handlers.onImu = [&](const ImuSample& s) {
      c.addImu(s);
      while (!waiting.empty() &&
             toSeconds(s.stampNs) >= toSeconds(waiting.front().stampNs) + waiting.front().points.back().time) {
        c.addScan(waiting.front());
        waiting.pop_front();
        if (c.scans >= limit) throw Done{};
      }
    };
    try {
      readBag(argv[1], handlers);
    } catch (const Done&) {
    }
    std::printf("scans: %zu, disagreements: %zu\n", c.scans, c.disagreements);
    c.clouds.print("image projection");
    std::printf("feature extraction: corners %zu / upstream %zu, surfaces %zu / upstream %zu\n", c.corners, c.upCorners,
                c.surfaces, c.upSurfaces);
    c.matches.print("map optimization");
    c.predictions.print("IMU preintegration");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    status = 1;
  }
  std::fflush(nullptr);
  _exit(status);  // upstream's nodes do not shut down cleanly outside ROS
}
