#include "livo_atlas/core/system_options.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "livo_atlas/frontend/vision/image_options.h"
#include "livo_atlas/sensor/extrinsics.h"

namespace livo_atlas {

FrontendMode SystemOptions::frontend_mode() const {
  if (!lidar_enabled) {
    throw std::invalid_argument("common.lidar_en must be enabled");
  }
  if (image_enabled) {
    if (!frontend.imu.enabled) {
      throw std::invalid_argument("common.img_en requires imu.imu_en");
    }
    return FrontendMode::kLidarInertialVisual;
  }
  return frontend.imu.enabled ? FrontendMode::kLidarInertial
                              : FrontendMode::kLidarOnly;
}

SystemOptions PrepareSystemOptions(SystemOptions options) {
  const auto mode = options.frontend_mode();
  if (options.frontend.openmp_threads <= 0) {
    throw std::invalid_argument("frontend.openmp_threads must be positive");
  }
  if (options.num_background_threads <= 0) {
    throw std::invalid_argument(
        "pose_graph.num_background_threads must be positive");
  }
  const auto& buffer = options.sensor_buffer;
  if (buffer.max_lidar_scans <= 0 || buffer.max_imu_samples <= 0 ||
      buffer.max_images <= 0) {
    throw std::invalid_argument(
        "sensor_buffer.max_lidar_scans, sensor_buffer.max_imu_samples and "
        "sensor_buffer.max_images must be positive");
  }
  if (!std::isfinite(buffer.max_span_s) || buffer.max_span_s <= 0) {
    throw std::invalid_argument(
        "sensor_buffer.max_span_s must be finite and positive");
  }
  ValidateKeyframeOptions(options.keyframes);
  ValidateSubmapOptions(options.submaps);
  if (options.submap_mode != SubmapMode::kKeyframeGroups &&
      options.submap_mode != SubmapMode::kOnline)
    throw std::invalid_argument("Invalid submaps.mode");
  if (options.submap_mode == SubmapMode::kOnline)
    ValidateOnlineSubmapOptions(options.submaps.max_keyframes,
                                options.online_submaps);
  if (options.submaps.enabled && !options.keyframes.enabled)
    throw std::invalid_argument("submaps.enabled requires keyframes.enabled");
  if (options.max_pending_keyframes == 0)
    throw std::invalid_argument(
        "pose_graph.max_pending_keyframes must be positive");
  if (options.loop_closure) {
    if (!options.keyframes.enabled || !options.submaps.enabled ||
        options.submap_mode != SubmapMode::kOnline ||
        options.submaps.max_keyframes >
            static_cast<int>(kMaxGeometryKeyframes)) {
      throw std::invalid_argument(
          "loop_closure.enabled requires keyframes and online submaps with at "
          "most 64 members");
    }
    ValidateLoopAdmissionOptions(*options.loop_closure);
  }
  if (options.geometry.enabled) {
    ValidateGeometryOptions(options.geometry);
    if (!options.keyframes.enabled || !options.submaps.enabled ||
        options.submap_mode != SubmapMode::kOnline ||
        options.submaps.max_keyframes >
            static_cast<int>(kMaxGeometryKeyframes)) {
      throw std::invalid_argument(
          "Geometry requires online submaps and at most 64 keyframes per "
          "submap");
    }
  }
  const auto& front = options.frontend;
  const auto& imu = front.imu;
  const auto& visual = front.visual;
  const auto& voxel_options = front.voxel_map;
  const auto& pre = options.preprocess;
  const auto error = ValidateImageOptions(front.calibration.camera, visual);
  if (!error.empty()) throw std::invalid_argument(error);
  for (const auto* transform : {&front.calibration.imu_from_lidar,
                                &front.calibration.camera_from_lidar}) {
    const auto transform_error = ValidateExtrinsic(*transform);
    if (!transform_error.empty()) throw std::invalid_argument(transform_error);
  }
  for (double value :
       {imu.gyroscope_covariance, imu.accelerometer_covariance,
        imu.gyroscope_bias_covariance, imu.accelerometer_bias_covariance,
        imu.inverse_exposure_covariance, visual.image_point_covariance,
        visual.outlier_threshold, visual.plot_time,
        options.colorizer.minimum_color_distance, pre.blind,
        front.surface_filter_size, options.imu_time_offset,
        options.exposure_time, voxel_options.max_voxel_size_,
        voxel_options.max_plane_normal_variance, voxel_options.sigma_num_,
        voxel_options.beam_err_, voxel_options.dept_err_,
        voxel_options.slide_distance_m}) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("runtime configuration must be finite");
    }
  }
  if (visual.image_point_covariance <= 0 || imu.gyroscope_covariance < 0 ||
      imu.accelerometer_covariance < 0 || imu.gyroscope_bias_covariance < 0 ||
      imu.accelerometer_bias_covariance < 0 ||
      imu.inverse_exposure_covariance < 0) {
    throw std::invalid_argument("invalid image or IMU covariance");
  }
  if (pre.scan_lines <= 0 || pre.scan_lines > 128 || pre.point_filter <= 0 ||
      pre.blind < 0 || pre.lidar_type < kLivox || pre.lidar_type > kRobosense) {
    throw std::invalid_argument("invalid preprocess configuration");
  }
  if (front.surface_filter_size <= 0 || imu.initialization_samples <= 0 ||
      voxel_options.max_layer_ < 0 ||
      static_cast<std::size_t>(voxel_options.max_layer_) >=
          voxel_options.layer_init_num_.size() ||
      voxel_options.max_voxel_size_ <= 0 ||
      voxel_options.max_points_num_ <= 0 ||
      voxel_options.max_iterations_ <= 0 || visual.max_iterations <= 0 ||
      voxel_options.half_map_size_voxels <= 0) {
    throw std::invalid_argument("invalid frontend or map bounds");
  }
  for (int count : voxel_options.layer_init_num_) {
    if (count <= 0) {
      throw std::invalid_argument(
          "lio.layer_init_num must contain positive integers");
    }
  }
  const auto& range = options.imu_time_range;
  if (!std::isfinite(range.minimum) || !std::isfinite(range.maximum) ||
      range.minimum >= range.maximum ||
      std::floor(range.minimum) != range.minimum ||
      std::floor(range.maximum) != range.maximum) {
    throw std::invalid_argument("invalid IMU timestamp range");
  }
  if (options.colorizer.scan_interval <= 0) {
    throw std::invalid_argument("publish/pub_scan_num must be positive");
  }
  options.exporter.mode = options.colorizer.mode = mode;
  options.exporter.calibration = front.calibration;
  options.colorizer.camera = front.calibration.camera;
  ValidateExportOptions(options.exporter);
  return options;
}

}  // namespace livo_atlas
