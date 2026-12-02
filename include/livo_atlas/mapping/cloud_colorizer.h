#ifndef LIVO_ATLAS_MAPPING_CLOUD_COLORIZER_H_
#define LIVO_ATLAS_MAPPING_CLOUD_COLORIZER_H_

#include <cstddef>
#include <cstdint>
#include <memory>

#include "livo_atlas/camera/camera_config.h"
#include "livo_atlas/frontend/frontend_result.h"
#include "livo_atlas/frontend/synchronized_measurements.h"
#include "livo_atlas/sensor/point_types.h"

namespace livo_atlas {

class Camera;

struct CloudColorizerOptions {
  CameraConfig camera;
  FrontendMode mode = FrontendMode::kLidarInertialVisual;
  int scan_interval = 1;
  double minimum_color_distance = 0.01;
  int max_pending_points = 2000000;
};

void ValidateCloudColorizerOptions(const CloudColorizerOptions& options);

struct CloudColorizerStats {
  std::size_t pending_points = 0;
  std::size_t peak_pending_points = 0;
  std::uint64_t dropped_points = 0;
};

class CloudColorizer {
 public:
  explicit CloudColorizer(const CloudColorizerOptions& options);
  ~CloudColorizer();
  CloudColorizer(const CloudColorizer&) = delete;
  CloudColorizer& operator=(const CloudColorizer&) = delete;

  // Null means no effective input cloud. A non-null empty cloud preserves
  // the publication cadence while color observations accumulate.
  ColoredCloud::ConstPtr Process(const FrontendResult& result);

  CloudColorizerStats GetStats() const;

 private:
  void AppendPending(const PointCloud& cloud);
  void Colorize(const FrontendResult& result, ColoredCloud* colored);

  const CloudColorizerOptions options_;
  std::unique_ptr<Camera> camera_;
  PointCloud::VectorType pending_;
  std::size_t oldest_pending_point_ = 0;
  std::size_t peak_pending_points_ = 0;
  std::uint64_t dropped_points_ = 0;
  int scan_count_ = 1;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_MAPPING_CLOUD_COLORIZER_H_
