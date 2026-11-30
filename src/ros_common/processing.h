#ifndef LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
#define LIVO_ATLAS_ROS_COMMON_PROCESSING_H_

#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros_common/sensor_queue.h"

namespace livo_atlas::ros_detail {

struct ProcessingStep {
  SyncStatus status;
  bool more_work;
};

// Transfer a bounded batch and perform at most one frontend update.
ProcessingStep ProcessSensors(SensorQueue& input, LivoSystem& system,
                              const LivoSystem::ResultCallback& result);

// Stop the subscription callbacks before draining.
void DrainSensors(SensorQueue& input, LivoSystem& system);

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
