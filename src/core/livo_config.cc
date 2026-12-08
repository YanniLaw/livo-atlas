#include "livo_atlas/core/livo_config.h"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <utility>

#include "livo_atlas/core/loop_closure_options.h"

namespace livo_atlas {
namespace {

std::string DefaultDirectory() {
  const char* base = std::getenv("ROS_HOME");
  if (base != nullptr && *base != '\0')
    return (std::filesystem::path(base) / "livo_atlas").string();
  base = std::getenv("HOME");
  if (base != nullptr && *base != '\0')
    return (std::filesystem::path(base) / ".ros/livo_atlas").string();
  return (std::filesystem::current_path() / "livo_atlas_output").string();
}

RigidTransform ReadTransform(ParameterReader& reader,
                             const std::string& rotation,
                             const std::string& translation) {
  RigidTransform result;
  const auto rotation_values = reader.NumberArray(rotation);
  const auto translation_values = reader.NumberArray(translation);
  const auto error =
      ParseExtrinsic(rotation_values, translation_values, &result);
  if (!error.empty())
    throw std::invalid_argument(reader.Name(rotation) + " / " +
                                reader.Name(translation) + ": " + error);
  return result;
}

void ReadExecutionOptions(ParameterReader& reader, LivoConfig& config) {
  config.system.stage_timing =
      reader.Boolean("diagnostics.stage_timing", config.system.stage_timing);
  config.publish_status =
      reader.Boolean("diagnostics.publish_status", config.publish_status);
  config.executor_threads =
      reader.Integer("ros.executor_threads", config.executor_threads);
  if (config.executor_threads < 2) {
    throw std::invalid_argument("ros.executor_threads must be at least 2");
  }
}

void ReadPoseGraphOptions(ParameterReader& reader, SystemOptions& options) {
  options.num_background_threads = reader.Integer(
      "pose_graph.num_background_threads", options.num_background_threads);
  const bool loop_enabled = reader.Boolean("loop_closure.enabled", false);
  const bool graph_enabled = reader.Boolean("pose_graph.enabled", loop_enabled);
  if (graph_enabled && !loop_enabled) {
    throw std::invalid_argument(
        "pose_graph.enabled requires loop_closure.enabled");
  }
  if (loop_enabled) {
    options.loop_closure = ReadLoopClosureOptions(reader);
    options.loop_closure->pose_graph_enabled = graph_enabled;
  }
  auto& loop = options.loop_closure;
  const auto default_capacity =
      loop ? loop->max_pending_keyframes
           : LoopAdmissionOptions{}.max_pending_keyframes;
  const auto limit = reader.Integer("pose_graph.max_pending_keyframes",
                                    static_cast<int>(default_capacity));
  if (limit <= 0)
    throw std::invalid_argument(
        "pose_graph.max_pending_keyframes must be positive");
  options.max_pending_keyframes = static_cast<std::size_t>(limit);
  if (loop) loop->max_pending_keyframes = *options.max_pending_keyframes;
}

MapPublisherOptions ReadMapPublisherOptions(ParameterReader& reader) {
  MapPublisherOptions options;
  options.enabled = reader.Boolean("global_output.enabled", options.enabled);
  options.publish_tf =
      reader.Boolean("global_output.publish_tf", options.publish_tf);
  options.map_frame =
      reader.String("global_output.map_frame", options.map_frame);
  options.submaps_enabled =
      reader.Boolean("global_output.submaps.enabled", options.submaps_enabled);
  options.trajectory.enabled = reader.Boolean(
      "global_output.trajectory.enabled", options.trajectory.enabled);
  options.trajectory.max_frequency_hz =
      reader.Number("global_output.trajectory.max_frequency_hz",
                    options.trajectory.max_frequency_hz);
  options.trajectory.max_keyframes =
      reader.Integer("global_output.trajectory.max_keyframes",
                     options.trajectory.max_keyframes);
  auto& geometry = options.geometry;
  geometry.enabled =
      reader.Boolean("global_output.geometry.enabled", geometry.enabled);
  geometry.max_frequency_hz = reader.Number(
      "global_output.geometry.max_frequency_hz", geometry.max_frequency_hz);
  geometry.max_keyframes = reader.Integer(
      "global_output.geometry.max_keyframes", geometry.max_keyframes);
  geometry.map.max_points = reader.Integer("global_output.geometry.max_points",
                                           geometry.map.max_points);
  geometry.map.max_cached_points =
      reader.Integer("global_output.geometry.max_cached_points",
                     geometry.map.max_cached_points);
  geometry.map.max_message_bytes =
      reader.Integer("global_output.geometry.max_message_bytes",
                     geometry.map.max_message_bytes);
  ValidateMapPublisherOptions(options);
  return options;
}

std::chrono::milliseconds ReadMilliseconds(ParameterReader& reader,
                                           const char* key,
                                           std::chrono::milliseconds fallback) {
  return std::chrono::milliseconds(
      reader.Integer(key, static_cast<int>(fallback.count())));
}

void ReadGaussianEvaluation(ParameterReader& reader,
                            OnlineGaussianOptions& gaussian) {
  gaussian.evaluation_enabled = reader.Boolean("gaussian.evaluation.enabled",
                                               gaussian.evaluation_enabled);
  gaussian.evaluation_split_file =
      reader.String("gaussian.evaluation.split_file",
                    gaussian.evaluation_split_file.string());
  gaussian.online_evaluation_enabled = reader.Boolean(
      "gaussian.evaluation.online_enabled", gaussian.online_evaluation_enabled);
  gaussian.evaluation_max_output_mib = reader.Integer(
      "gaussian.evaluation.max_output_mib", gaussian.evaluation_max_output_mib);
  gaussian.evaluation_min_free_disk_mib =
      reader.Integer("gaussian.evaluation.min_free_disk_mib",
                     gaussian.evaluation_min_free_disk_mib);
  if (gaussian.online_evaluation_enabled &&
      (!gaussian.evaluation_enabled || !gaussian.joint_render_enabled))
    throw std::invalid_argument(
        "Online evaluation requires isolation and joint render engine");
  if (gaussian.evaluation_enabled &&
      (!gaussian.enabled || !gaussian.persist_submaps ||
       gaussian.evaluation_split_file.empty()))
    throw std::invalid_argument(
        "Gaussian evaluation requires persistence and a frozen split file");
}

OnlineGaussianOptions ReadGaussianOptions(ParameterReader& reader) {
  OnlineGaussianOptions gaussian;
  gaussian.enabled = reader.Boolean("gaussian.enabled", gaussian.enabled);
  gaussian.persist_submaps =
      reader.Boolean("gaussian.persist_submaps", gaussian.persist_submaps);
  gaussian.finalize_on_shutdown = reader.Boolean(
      "gaussian.finalize_on_shutdown", gaussian.finalize_on_shutdown);
  gaussian.joint_render_enabled = reader.Boolean(
      "gaussian.joint_render_enabled", gaussian.joint_render_enabled);
  gaussian.free_camera_enabled = reader.Boolean("gaussian.free_camera_enabled",
                                                gaussian.free_camera_enabled);
  const auto render_policy =
      reader.String("gaussian.joint_render_policy", "temporal");
  if (render_policy == "spatial") {
    gaussian.joint_render_policy = GaussianRenderPolicy::kSpatial;
    if (!gaussian.enabled || !gaussian.persist_submaps ||
        !gaussian.joint_render_enabled)
      throw std::invalid_argument(
          "Spatial rendering requires Gaussian persistence and joint "
          "rendering");
  } else if (render_policy != "temporal") {
    throw std::invalid_argument("Unknown Gaussian joint render policy");
  }
  if (gaussian.joint_render_enabled &&
      (!gaussian.enabled || !gaussian.persist_submaps))
    throw std::invalid_argument(
        "Joint rendering requires Gaussian persistence");
  if (gaussian.free_camera_enabled &&
      (!gaussian.enabled || !gaussian.persist_submaps))
    throw std::invalid_argument("Free camera requires Gaussian persistence");
  if (gaussian.finalize_on_shutdown &&
      (!gaussian.enabled || !gaussian.persist_submaps))
    throw std::invalid_argument("Gaussian finalization requires persistence");
  if (gaussian.persist_submaps && !gaussian.enabled)
    throw std::invalid_argument(
        "Gaussian persistence requires gaussian.enabled");
  ReadGaussianEvaluation(reader, gaussian);
  if (!gaussian.enabled) return gaussian;

  gaussian.socket_path =
      reader.String("gaussian.socket_path", gaussian.socket_path.string());
  gaussian.output_directory = reader.String("gaussian.output_directory",
                                            gaussian.output_directory.string());
  gaussian.connect_timeout = ReadMilliseconds(
      reader, "gaussian.connect_timeout_ms", gaussian.connect_timeout);
  gaussian.transfer_timeout = ReadMilliseconds(
      reader, "gaussian.transfer_timeout_ms", gaussian.transfer_timeout);
  gaussian.job_timeout =
      ReadMilliseconds(reader, "gaussian.job_timeout_ms", gaussian.job_timeout);
  gaussian.shutdown_timeout = ReadMilliseconds(
      reader, "gaussian.shutdown_timeout_ms", gaussian.shutdown_timeout);
  gaussian.finalize_timeout = ReadMilliseconds(
      reader, "gaussian.finalize_timeout_ms", gaussian.finalize_timeout);
  if (gaussian.joint_render_enabled) {
    gaussian.joint_render_interval =
        ReadMilliseconds(reader, "gaussian.joint_render_interval_ms",
                         gaussian.joint_render_interval);
  }
  if (gaussian.free_camera_enabled) {
    gaussian.free_camera_interval =
        ReadMilliseconds(reader, "gaussian.free_camera_interval_ms",
                         gaussian.free_camera_interval);
  }
  if (gaussian.joint_render_enabled || gaussian.free_camera_enabled) {
    gaussian.joint_render_timeout =
        ReadMilliseconds(reader, "gaussian.joint_render_timeout_ms",
                         gaussian.joint_render_timeout);
  }
  ValidateOnlineGaussianOptions(gaussian);
  return gaussian;
}

GaussianRenderOptions ReadGaussianRenderOptions(
    ParameterReader& reader, const OnlineGaussianOptions& gaussian) {
  GaussianRenderOptions preview;
  preview.enabled = reader.Boolean("gaussian.publish_preview", preview.enabled);
  preview.optical_frame =
      reader.String("gaussian.preview_frame_id", preview.optical_frame);
  preview.minimum_interval = gaussian.joint_render_interval;
  return preview;
}

void ReadSubmapOptions(ParameterReader& reader, SystemOptions& options) {
  auto& keyframes = options.keyframes;
  keyframes.enabled = reader.Boolean("keyframes.enabled", keyframes.enabled);
  keyframes.translation_threshold = reader.Number(
      "keyframes.translation_threshold", keyframes.translation_threshold);
  keyframes.rotation_threshold_deg = reader.Number(
      "keyframes.rotation_threshold_deg", keyframes.rotation_threshold_deg);
  keyframes.time_threshold =
      reader.Number("keyframes.time_threshold", keyframes.time_threshold);
  auto& submaps = options.submaps;
  submaps.enabled = reader.Boolean("submaps.enabled", submaps.enabled);
  submaps.max_keyframes =
      reader.Integer("submaps.max_keyframes", submaps.max_keyframes);
  const auto submap_mode = reader.String("submaps.mode", "keyframe_groups");
  if (submap_mode == "online") {
    options.submap_mode = SubmapMode::kOnline;
    auto& online = options.online_submaps;
    online.translation_threshold = reader.Number(
        "submaps.online.translation_threshold", online.translation_threshold);
    online.rotation_threshold_deg = reader.Number(
        "submaps.online.rotation_threshold_deg", online.rotation_threshold_deg);
    online.time_threshold =
        reader.Number("submaps.online.time_threshold", online.time_threshold);
    online.support_keyframes = reader.Integer(
        "submaps.online.support_keyframes", online.support_keyframes);
  } else if (submap_mode != "keyframe_groups") {
    throw std::invalid_argument(
        "submaps.mode must be keyframe_groups or online");
  }
}

void ReadGeometryOptions(ParameterReader& reader, bool read_geometry,
                         GeometryOptions& geometry) {
  geometry.enabled =
      reader.Boolean("submaps.geometry.enabled", geometry.enabled);
  if (!geometry.enabled && !read_geometry) return;
  geometry.voxel_size =
      reader.Number("submaps.geometry.voxel_size", geometry.voxel_size);
  geometry.min_points_per_voxel = reader.Integer(
      "submaps.geometry.min_points_per_voxel", geometry.min_points_per_voxel);
  geometry.max_plane_rms =
      reader.Number("submaps.geometry.max_plane_rms", geometry.max_plane_rms);
  geometry.max_plane_ratio = reader.Number("submaps.geometry.max_plane_ratio",
                                           geometry.max_plane_ratio);
  geometry.max_voxels_per_submap = reader.Integer(
      "submaps.geometry.max_voxels_per_submap", geometry.max_voxels_per_submap);
  geometry.max_points_per_keyframe =
      reader.Integer("submaps.geometry.max_points_per_keyframe",
                     geometry.max_points_per_keyframe);
  geometry.max_resident_submaps = reader.Integer(
      "submaps.geometry.max_resident_submaps", geometry.max_resident_submaps);
  ValidateGeometryOptions(geometry);
}

void ReadSensorOptions(ParameterReader& reader, LivoConfig& config) {
  auto& options = config.system;
  config.lidar_topic = reader.String("common.lid_topic", config.lidar_topic);
  config.imu_topic = reader.String("common.imu_topic", config.imu_topic);
  config.image_topic = reader.String("common.img_topic", config.image_topic);
  config.image_queue_size =
      reader.Integer("publish.image_queue_size", config.image_queue_size);
  if (config.image_queue_size <= 0)
    throw std::invalid_argument(reader.Name("publish.image_queue_size") +
                                ": must be positive");
  options.driver_fix =
      reader.Boolean("common.ros_driver_bug_fix", options.driver_fix);
  options.buffer_before_first_lidar = reader.Boolean(
      "common.buffer_before_first_lidar", options.buffer_before_first_lidar);
  // The legacy ROS configuration enables images by default.
  options.image_enabled = reader.Integer("common.img_en", 1) != 0;
  options.lidar_enabled =
      reader.Integer("common.lidar_en", options.lidar_enabled ? 1 : 0) != 0;
  auto& buffer = options.sensor_buffer;
  buffer.max_lidar_scans =
      reader.Integer("sensor_buffer.max_lidar_scans", buffer.max_lidar_scans);
  buffer.max_imu_samples =
      reader.Integer("sensor_buffer.max_imu_samples", buffer.max_imu_samples);
  buffer.max_images =
      reader.Integer("sensor_buffer.max_images", buffer.max_images);
  buffer.max_span_s =
      reader.Number("sensor_buffer.max_span_s", buffer.max_span_s);
  options.exposure_time =
      reader.Number("time_offset.exposure_time_init", options.exposure_time);
  config.image_time_offset =
      reader.Number("time_offset.img_time_offset", config.image_time_offset);
  options.imu_time_offset =
      reader.Number("time_offset.imu_time_offset", options.imu_time_offset);
  config.lidar_time_offset =
      reader.Number("time_offset.lidar_time_offset", config.lidar_time_offset);
  if (config.lidar_topic.empty())
    throw std::invalid_argument(reader.Name("common.lid_topic") +
                                " must not be empty");
  if (config.imu_topic.empty())
    throw std::invalid_argument(reader.Name("common.imu_topic") +
                                " must not be empty");
  if (config.image_topic.empty())
    throw std::invalid_argument(reader.Name("common.img_topic") +
                                " must not be empty");
}

void ReadImuOptions(ParameterReader& reader, SystemOptions& options) {
  auto& imu = options.frontend.imu;
  options.propagate_imu =
      reader.Boolean("uav.imu_rate_odom", options.propagate_imu);
  options.frontend.align_gravity =
      reader.Boolean("uav.gravity_align_en", options.frontend.align_gravity);
  imu.gyroscope_covariance =
      reader.Number("imu.gyr_cov", imu.gyroscope_covariance);
  imu.accelerometer_covariance =
      reader.Number("imu.acc_cov", imu.accelerometer_covariance);
  imu.gyroscope_bias_covariance =
      reader.Number("imu.b_gyr_cov", imu.gyroscope_bias_covariance);
  imu.accelerometer_bias_covariance =
      reader.Number("imu.b_acc_cov", imu.accelerometer_bias_covariance);
  imu.initialization_samples =
      reader.Integer("imu.imu_int_frame", imu.initialization_samples);
  imu.enabled = reader.Boolean("imu.imu_en", options.image_enabled);
  imu.estimate_gravity =
      reader.Boolean("imu.gravity_est_en", imu.estimate_gravity);
  imu.estimate_bias = reader.Boolean("imu.ba_bg_est_en", imu.estimate_bias);
  imu.inverse_exposure_covariance =
      reader.Number("vio.inv_expo_cov", imu.inverse_exposure_covariance);
}

void ReadVisionOptions(ParameterReader& reader, VisualOptions& visual) {
  visual.normal_enabled =
      reader.Boolean("vio.normal_en", visual.normal_enabled);
  visual.inverse_composition =
      reader.Boolean("vio.inverse_composition_en", visual.inverse_composition);
  visual.max_iterations =
      reader.Integer("vio.max_iterations", visual.max_iterations);
  visual.image_point_covariance =
      reader.Number("vio.img_point_cov", visual.image_point_covariance);
  visual.raycast = reader.Boolean("vio.raycast_en", visual.raycast);
  visual.estimate_exposure =
      reader.Boolean("vio.exposure_estimate_en", visual.estimate_exposure);
  visual.grid_size = reader.Integer("vio.grid_size", visual.grid_size);
  visual.grid_rows = reader.Integer("vio.grid_n_height", visual.grid_rows);
  visual.patch_pyramid_levels =
      reader.Integer("vio.patch_pyrimid_level", visual.patch_pyramid_levels);
  visual.patch_size = reader.Integer("vio.patch_size", visual.patch_size);
  visual.outlier_threshold =
      reader.Number("vio.outlier_threshold", visual.outlier_threshold);
  visual.plot_time = reader.Number("debug.plot_time", visual.plot_time);
  visual.plot_frame_count =
      reader.Integer("debug.frame_cnt", visual.plot_frame_count);
}

void ReadLidarOptions(ParameterReader& reader, SystemOptions& options) {
  auto& pre = options.preprocess;
  pre.blind = reader.Number("preprocess.blind", pre.blind);
  options.frontend.surface_filter_size = reader.Number(
      "preprocess.filter_size_surf", options.frontend.surface_filter_size);
  options.hilti = reader.Boolean("preprocess.hilti_en", options.hilti);
  pre.lidar_type = reader.Integer("preprocess.lidar_type", pre.lidar_type);
  pre.scan_lines = reader.Integer("preprocess.scan_line", pre.scan_lines);
  pre.point_filter =
      reader.Integer("preprocess.point_filter_num", pre.point_filter);
  pre.features =
      reader.Boolean("preprocess.feature_extract_enabled", pre.features);
  auto& voxel_options = options.frontend.voxel_map;
  voxel_options.is_pub_plane_map_ =
      reader.Boolean("publish.pub_plane_en", voxel_options.is_pub_plane_map_);
  voxel_options.max_layer_ =
      reader.Integer("lio.max_layer", voxel_options.max_layer_);
  voxel_options.max_voxel_size_ =
      reader.Number("lio.voxel_size", voxel_options.max_voxel_size_);
  voxel_options.max_plane_normal_variance = reader.Number(
      "lio.min_eigen_value", voxel_options.max_plane_normal_variance);
  voxel_options.sigma_num_ =
      reader.Number("lio.sigma_num", voxel_options.sigma_num_);
  voxel_options.beam_err_ =
      reader.Number("lio.beam_err", voxel_options.beam_err_);
  voxel_options.dept_err_ =
      reader.Number("lio.dept_err", voxel_options.dept_err_);
  voxel_options.layer_init_num_ =
      reader.IntegerArray("lio.layer_init_num", voxel_options.layer_init_num_);
  voxel_options.max_points_num_ =
      reader.Integer("lio.max_points_num", voxel_options.max_points_num_);
  voxel_options.max_iterations_ =
      reader.Integer("lio.max_iterations", voxel_options.max_iterations_);
  voxel_options.map_sliding_en =
      reader.Boolean("local_map.map_sliding_en", voxel_options.map_sliding_en);
  voxel_options.half_map_size_voxels = reader.Integer(
      "local_map.half_map_size", voxel_options.half_map_size_voxels);
  voxel_options.slide_distance_m =
      reader.Number("local_map.sliding_thresh", voxel_options.slide_distance_m);
}

void ReadFrontendOptions(ParameterReader& reader, SystemOptions& options) {
  auto& front = options.frontend;
  front.openmp_threads =
      reader.Integer("frontend.openmp_threads", front.openmp_threads);
  ReadImuOptions(reader, options);
  ReadVisionOptions(reader, front.visual);
  ReadLidarOptions(reader, options);
  auto& colorizer = options.colorizer;
  colorizer.minimum_color_distance = reader.Number(
      "publish.blind_rgb_points", colorizer.minimum_color_distance);
  colorizer.scan_interval =
      reader.Integer("publish.pub_scan_num", colorizer.scan_interval);
  colorizer.max_pending_points = reader.Integer(
      "publish.max_pending_color_points", colorizer.max_pending_points);
  front.output_effective_points = reader.Boolean("publish.pub_effect_point_en",
                                                 front.output_effective_points);
  front.dense_cloud = reader.Boolean("publish.dense_map_en", front.dense_cloud);
}

void ReadExportOptions(ParameterReader& reader, ExportOptions& output) {
  output.sequence_name = reader.String("evo.seq_name", output.sequence_name);
  output.trajectory = reader.Boolean("evo.pose_output_en", output.trajectory);
  output.pcd_interval =
      reader.Integer("pcd_save.interval", output.pcd_interval);
  output.pcd = reader.Boolean("pcd_save.pcd_save_en", output.pcd);
  output.pcd_type = reader.Integer("pcd_save.type", output.pcd_type);
  output.images = reader.Boolean("image_save.img_save_en", output.images);
  output.image_interval =
      reader.Integer("image_save.interval", output.image_interval);
  output.colmap = reader.Boolean("pcd_save.colmap_output_en", output.colmap);
  output.voxel_size =
      reader.Number("pcd_save.filter_size_pcd", output.voxel_size);
  output.directory = reader.String("output.directory", DefaultDirectory());
  output.async_products =
      reader.Boolean("output.async_products", output.async_products);
  output.max_pending_product_mib = reader.Integer(
      "output.max_pending_product_mib", output.max_pending_product_mib);
}

void ReadCalibration(ParameterReader& reader, Calibration& calibration) {
  calibration.imu_from_lidar = ReadTransform(reader, "extrin_calib.extrinsic_R",
                                             "extrin_calib.extrinsic_T");
  calibration.camera_from_lidar =
      ReadTransform(reader, "extrin_calib.Rcl", "extrin_calib.Pcl");
  auto& camera = calibration.camera;
  camera.model = reader.String("cam_model", camera.model);
  camera.width = reader.Integer("cam_width", camera.width);
  camera.height = reader.Integer("cam_height", camera.height);
  camera.fx = reader.Number("cam_fx", std::numeric_limits<double>::quiet_NaN());
  camera.fy = reader.Number("cam_fy", std::numeric_limits<double>::quiet_NaN());
  camera.cx = reader.Number("cam_cx", std::numeric_limits<double>::quiet_NaN());
  camera.cy = reader.Number("cam_cy", std::numeric_limits<double>::quiet_NaN());
  camera.scale = reader.Number("scale", camera.scale);
  for (int i = 0; i < 4; ++i) {
    const std::string name = camera.model == "Pinhole"
                                 ? "cam_d" + std::to_string(i)
                                 : "k" + std::to_string(i + 1);
    try {
      camera.distortion[i] = reader.Number(name, camera.distortion[i]);
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument(std::string("camera distortion: ") +
                                  error.what());
    }
  }
}

void ValidateDependencies(const LivoConfig& config) {
  const auto& options = config.system;
  const auto& gaussian = config.gaussian;
  const auto& preview = config.gaussian_render;
  if (preview.enabled && (!gaussian.enabled || !gaussian.persist_submaps ||
                          !gaussian.joint_render_enabled))
    throw std::invalid_argument(
        "Gaussian preview publication requires persistent joint rendering");
  ValidateGaussianRenderOptions(preview, config.map_publisher.map_frame);
  const bool has_online_submaps = options.keyframes.enabled &&
                                  options.submaps.enabled &&
                                  options.submap_mode == SubmapMode::kOnline;
  if (config.map_publisher.enabled && !has_online_submaps)
    throw std::invalid_argument(
        "global_output.enabled requires keyframes and online submaps");
  if (gaussian.enabled && !has_online_submaps)
    throw std::invalid_argument(
        "gaussian.enabled requires keyframes and online submaps");
  if (config.map_publisher.geometry.enabled &&
      options.submaps.max_keyframes > static_cast<int>(kMaxGeometryKeyframes))
    throw std::invalid_argument(
        "Geometry map output requires at most 64 members per submap");
  if (config.map_publisher.submaps_enabled &&
      options.submaps.max_keyframes > static_cast<int>(kMaxGeometryKeyframes))
    throw std::invalid_argument(
        "Submap queries require at most 64 members per submap");
}

}  // namespace

LivoConfig LoadLivoConfig(ParameterReader& reader) {
  LivoConfig config;
  ReadExecutionOptions(reader, config);
  ReadPoseGraphOptions(reader, config.system);
  config.map_publisher = ReadMapPublisherOptions(reader);
  config.gaussian = ReadGaussianOptions(reader);
  config.gaussian_render = ReadGaussianRenderOptions(reader, config.gaussian);
  ReadSubmapOptions(reader, config.system);
  ReadGeometryOptions(reader,
                      config.map_publisher.geometry.enabled ||
                          config.map_publisher.submaps_enabled,
                      config.system.geometry);
  ReadSensorOptions(reader, config);
  ReadFrontendOptions(reader, config.system);
  ReadExportOptions(reader, config.system.exporter);
  ReadCalibration(reader, config.system.frontend.calibration);

  config.system = PrepareSystemOptions(std::move(config.system));
  ValidateDependencies(config);
  return config;
}

}  // namespace livo_atlas
