#pragma once
// Derived from LIO-SAM (BSD 3-Clause); see licenses/LIO-SAM-BSD-3-Clause.txt.
#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/image_projection.hpp"

namespace lio_sam_offline {

struct Features {
  MapCloud corners, surfaces;  // surfaces are thinned to odometrySurfLeafSize per ring
};

// Picks sharp (corner) and flat (surface) points. The result depends only on the arguments.
Features extractFeatures(const ProjectedScan& scan, const Config& config);

}  // namespace lio_sam_offline
