#ifndef LIVO_ATLAS_FRONTEND_SYNCHRONIZED_MEASUREMENTS_H_
#define LIVO_ATLAS_FRONTEND_SYNCHRONIZED_MEASUREMENTS_H_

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

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_FRONTEND_SYNCHRONIZED_MEASUREMENTS_H_
