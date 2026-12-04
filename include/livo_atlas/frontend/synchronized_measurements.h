#ifndef LIVO_ATLAS_FRONTEND_SYNCHRONIZED_MEASUREMENTS_H_
#define LIVO_ATLAS_FRONTEND_SYNCHRONIZED_MEASUREMENTS_H_

#include <deque>
#include <vector>

#include <opencv2/core/mat.hpp>

#include "livo_atlas/sensor/measurements.h"

namespace livo_atlas {

enum class FrontendMode {
  kLidarOnly = 0,
  kLidarInertial = 1,
  kLidarInertialVisual = 2
};

enum class UpdateKind {
  kWaiting = 0,
  kVisual = 1,
  kLidarInertial = 2,
  kLidarOnly = 3
};

// One ready update. Sensor timestamps are in seconds. The reference time is
// the previous estimate time or the first LiDAR anchor during initialization.
struct SynchronizedUpdate {
  UpdateKind kind = UpdateKind::kWaiting;
  double timestamp = 0.0;
  double reference_time = -1.0;
  double scan_start_time = 0.0;
  PointCloud::ConstPtr cloud;
  std::vector<Imu> imu;
  cv::Mat image;
};

// Sensor timestamps use seconds. PointTimeOffsetMs reports point offsets in
// milliseconds from the cloud time origin.
struct UpdateMeasurements {
  double visual_update_time = 0.0;
  double lidar_update_time = 0.0;
  std::deque<Imu> imu;
  cv::Mat image;
};

// Compatibility for standalone callers that use the original workspace API.
struct SynchronizedMeasurements {
  double scan_start_time = -0.0;
  double scan_end_time = 0.0;
  // The estimator advances this after processing, not the synchronizer.
  double last_lidar_update_time = -1.0;
  PointCloud::Ptr lidar_cloud{new PointCloud};
  PointCloud::Ptr current_cloud{new PointCloud};
  PointCloud::Ptr next_cloud{new PointCloud};
  std::deque<UpdateMeasurements> updates;
  UpdateKind update_kind = UpdateKind::kWaiting;
  int scan_cursor = 0;

  SynchronizedUpdate ToUpdate(bool use_imu) const {
    SynchronizedUpdate update;
    update.kind = update_kind;
    update.reference_time = last_lidar_update_time;
    update.scan_start_time = scan_start_time;
    if (!use_imu) {
      update.cloud = lidar_cloud;
    } else if (update_kind == UpdateKind::kLidarInertial) {
      update.cloud = current_cloud;
    }
    if (!updates.empty()) {
      const auto& group = updates.back();
      const bool use_visual_time = update_kind == UpdateKind::kVisual ||
                                   (use_imu &&
                                    update_kind != UpdateKind::kLidarInertial);
      update.timestamp =
          use_visual_time ? group.visual_update_time : group.lidar_update_time;
      update.imu.assign(group.imu.begin(), group.imu.end());
      update.image = group.image;
    }
    return update;
  }
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_FRONTEND_SYNCHRONIZED_MEASUREMENTS_H_
