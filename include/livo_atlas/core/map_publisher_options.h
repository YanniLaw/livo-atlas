#ifndef LIVO_ATLAS_CORE_MAP_PUBLISHER_OPTIONS_H_
#define LIVO_ATLAS_CORE_MAP_PUBLISHER_OPTIONS_H_

#include <string>

#include "livo_atlas/core/geometry_map_worker_options.h"
#include "livo_atlas/core/keyframe_trajectory_worker_options.h"

namespace livo_atlas {

// Pose, TF, keyframe trajectory, geometry and submap queries.
struct MapPublisherOptions {
  bool enabled = false;
  bool publish_tf = true;
  std::string map_frame = "map";
  KeyframeTrajectoryWorkerOptions trajectory;
  GeometryMapWorkerOptions geometry;
  bool submaps_enabled = false;
};

// Validates the output's own frame contract when enabled. Storage requirements
// belong to the shared application configuration, not a standalone publisher.
void ValidateMapPublisherOptions(const MapPublisherOptions& options);

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_CORE_MAP_PUBLISHER_OPTIONS_H_
