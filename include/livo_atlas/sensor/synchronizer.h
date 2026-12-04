#ifndef LIVO_ATLAS_SENSOR_SYNCHRONIZER_H_
#define LIVO_ATLAS_SENSOR_SYNCHRONIZER_H_

#include <deque>

#include "livo_atlas/frontend/synchronized_measurements.h"
#include "livo_atlas/sensor/measurements.h"

namespace livo_atlas {

struct SensorBuffers {
  std::deque<TimedPointCloud> point_clouds;
  std::deque<Imu> imu;
  std::deque<TimedImage> images;
  // LiDAR-inertial coverage time before any final adapter timestamp rounding.
  // An offline reader can use the latest IMU sample's timestamp.
  double latest_imu_time = -1.0;
};

enum class SyncStatus { kWaiting, kReady, kImageDropped, kInvalidCloud };

class SensorSynchronizer {
 public:
  explicit SensorSynchronizer(
      FrontendMode mode = FrontendMode::kLidarInertialVisual,
      double exposure_time = 0.0);

  // Call on the frontend's executor with the most recent estimate time.
  // Queues contain measurements in acquisition order. Only kReady replaces
  // the output, whose payload can outlive subsequent synchronization calls.
  SyncStatus TrySynchronize(SensorBuffers* buffers, double estimate_time,
                            SynchronizedUpdate* update);

  // Compatibility for callers that keep synchronization state in measurements.
  SyncStatus TrySynchronize(SensorBuffers* buffers,
                            SynchronizedMeasurements* measurements) const;

 private:
  FrontendMode mode_;
  double exposure_time_;
  double first_lidar_time_ = -1.0;
  UpdateKind last_update_ = UpdateKind::kWaiting;
  PointCloud remaining_cloud_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_SENSOR_SYNCHRONIZER_H_
