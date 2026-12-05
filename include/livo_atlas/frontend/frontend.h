#ifndef LIVO_ATLAS_FRONTEND_FRONTEND_H_
#define LIVO_ATLAS_FRONTEND_FRONTEND_H_

#include <pcl/filters/voxel_grid.h>

#include <memory>
#include <vector>

#include "livo_atlas/common/filter_state.h"
#include "livo_atlas/frontend/diagnostics.h"
#include "livo_atlas/frontend/frontend_options.h"
#include "livo_atlas/frontend/frontend_result.h"
#include "livo_atlas/frontend/synchronized_measurements.h"
#include "livo_atlas/mapping/point_with_covariance.h"
#include "livo_atlas/sensor/point_types.h"

namespace livo_atlas {

class Camera;
class ImuProcessor;
class VIOManager;
class VoxelMapManager;

class Frontend {
 public:
  // Options must satisfy the existing calibration/image/grid constraints.
  explicit Frontend(const FrontendOptions& options);
  ~Frontend();
  Frontend(const Frontend&) = delete;
  Frontend& operator=(const Frontend&) = delete;

  // Called by one executor for each ready update.
  FrontendResult Process(const SynchronizedUpdate& update);
  // A non-null timing records phases of a successful LiDAR update.
  FrontendResult Process(const SynchronizedUpdate& update, LioTiming* timing);
  // Both outputs are reset. Only the successful update's kind is populated.
  FrontendResult Process(const SynchronizedUpdate& update, LioTiming* lio_timing,
                         VioTiming* vio_timing);
  // Compatibility for standalone callers that share a synchronization buffer.
  FrontendResult Process(SynchronizedMeasurements* measurements);
  double estimate_time() const;
  const FilterState& state() const;
  bool imu_needs_initialization() const;
  // Returns zero when IMU is disabled or initialization has not completed.
  double imu_mean_acceleration_norm() const;

 private:
  FrontendResult ProcessUpdate(const SynchronizedUpdate& update, cv::Mat& image,
                               LioTiming* lio_timing, VioTiming* vio_timing);
  void CaptureOutput(FrontendResult* result);
  void AlignGravity();
  void TransformLidarCloudToWorld(const PointCloud::Ptr& lidar_cloud,
                                  PointCloud* world_cloud);
  bool ProcessLidar(LioTiming* timing);
  bool ProcessVisual(cv::Mat& image, double relative_time, VioTiming* timing);

  FrontendOptions options_;
  double estimate_time_ = -1.0;
  double cloud_timestamp_ = 0;
  FilterState state_;
  FilterState propagated_;
  std::unique_ptr<ImuProcessor> imu_;
  std::unique_ptr<VoxelMapManager> map_;
  // The visual manager borrows the camera; member order keeps it alive longer.
  std::unique_ptr<Camera> camera_;
  std::unique_ptr<VIOManager> visual_;
  PointCloud::Ptr undistorted_{new PointCloud};
  PointCloud::Ptr downsampled_lidar_cloud_{new PointCloud};
  PointCloud::Ptr downsampled_world_cloud_{new PointCloud};
  PointCloud::Ptr world_{new PointCloud};
  std::vector<PointWithCovariance> points_;
  pcl::VoxelGrid<Point> filter_;
  bool started_ = false;
  bool map_initialized_ = false;
  bool gravity_aligned_ = false;
  double first_lidar_time_ = 0.0;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_FRONTEND_FRONTEND_H_
