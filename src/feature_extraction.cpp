#include "lio_sam_offline/feature_extraction.hpp"

#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace lio_sam_offline {
namespace {

constexpr int kMargin = 5;  // points on each side used to judge sharpness
constexpr int kSegments = 6, kMaxCornersPerSegment = 20;

struct Sharpness {
  float value = 0;
  std::size_t index = 0;
};

class Extractor {
 public:
  Extractor(const ProjectedScan& scan, const Config& config)
      : scan_(scan), config_(config), size_(static_cast<int>(scan.cloud.size())), order_(size_), sharpness_(size_, 0.0f),
        used_(size_, 0), corner_(size_, 0) {}

  Features run() {
    measureSharpness();
    excludeUnreliablePoints();
    Features out;
    pcl::VoxelGrid<pcl::PointXYZI> thin;
    thin.setLeafSize(config_.odometrySurfLeafSize, config_.odometrySurfLeafSize, config_.odometrySurfLeafSize);
    for (std::size_t ring = 0; ring + 1 < scan_.ringBegin.size(); ++ring) {
      MapCloud::Ptr flat(new MapCloud);
      const int begin = scan_.ringBegin[ring] - 1 + kMargin, end = scan_.ringBegin[ring + 1] - 1 - kMargin;
      for (int s = 0; s < kSegments; ++s) {
        // Clamped so that every neighbour looked at below exists.
        const int first = std::max((begin * (kSegments - s) + end * s) / kSegments, kMargin);
        const int last = (begin * (kSegments - 1 - s) + end * (s + 1)) / kSegments - 1;
        if (first < last) pickFromSegment(first, last, out.corners, *flat);
      }
      if (flat->empty()) continue;
      MapCloud thinned;
      thin.setInputCloud(flat);
      thin.filter(thinned);
      out.surfaces += thinned;
    }
    return out;
  }

 private:
  void measureSharpness() {
    const auto& r = scan_.range;
    for (int i = kMargin; i < size_ - kMargin; ++i) {
      const float d =
          r[i - 5] + r[i - 4] + r[i - 3] + r[i - 2] + r[i - 1] - r[i] * 10 + r[i + 1] + r[i + 2] + r[i + 3] + r[i + 4] + r[i + 5];
      sharpness_[i] = d * d;
      order_[i] = {sharpness_[i], static_cast<std::size_t>(i)};
    }
  }

  // Edges of things that hide what is behind them, and surfaces nearly parallel to the beam.
  void excludeUnreliablePoints() {
    const auto& r = scan_.range;
    for (int i = kMargin; i < size_ - kMargin - 1; ++i) {
      if (std::abs(scan_.column[i + 1] - scan_.column[i]) < 10) {
        if (r[i] - r[i + 1] > 0.3)
          std::fill_n(used_.begin() + i - 5, 6, 1);
        else if (r[i + 1] - r[i] > 0.3)
          std::fill_n(used_.begin() + i + 1, 6, 1);
      }
      if (std::abs(r[i - 1] - r[i]) > 0.02 * r[i] && std::abs(r[i + 1] - r[i]) > 0.02 * r[i]) used_[i] = 1;
    }
  }

  // Marks a point and its close neighbours so features stay spread out.
  void use(int i) {
    used_[i] = 1;
    for (const int step : {1, -1}) {
      for (int n = 1; n <= kMargin; ++n) {
        const int at = i + step * n;
        if (std::abs(scan_.column[at] - scan_.column[at - step]) > 10) break;
        used_[at] = 1;
      }
    }
  }

  void pickFromSegment(int first, int last, MapCloud& corners, MapCloud& flat) {
    // As upstream, `last` itself is left out of the sort.
    std::sort(order_.begin() + first, order_.begin() + last,
              [](const Sharpness& a, const Sharpness& b) { return a.value < b.value; });
    int picked = 0;
    for (int k = last; k >= first; --k) {
      const int i = static_cast<int>(order_[k].index);
      if (used_[i] || sharpness_[i] <= config_.edgeThreshold) continue;
      if (++picked > kMaxCornersPerSegment) break;
      corner_[i] = 1;
      corners.push_back(scan_.cloud[i]);
      use(i);
    }
    // Flat points claim their neighbours too, which limits corners in the next segment.
    for (int k = first; k <= last; ++k) {
      const int i = static_cast<int>(order_[k].index);
      if (!used_[i] && sharpness_[i] < config_.surfThreshold) use(i);
    }
    for (int k = first; k <= last; ++k)
      if (!corner_[k]) flat.push_back(scan_.cloud[k]);
  }

  const ProjectedScan& scan_;
  const Config& config_;
  int size_;
  std::vector<Sharpness> order_;
  std::vector<float> sharpness_;
  std::vector<std::uint8_t> used_, corner_;
};

}  // namespace

Features extractFeatures(const ProjectedScan& scan, const Config& config) { return Extractor(scan, config).run(); }

}  // namespace lio_sam_offline
