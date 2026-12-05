/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "livo_atlas/frontend/frontend.h"

#include <pcl/filters/voxel_grid.h>

#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "livo_atlas/camera/camera_factory.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/tic_toc.h"
#include "livo_atlas/frontend/imu/imu_processor.h"
#include "livo_atlas/frontend/vision/vio.h"

namespace livo_atlas {

Frontend::Frontend(const FrontendOptions& options)
    : options_(options),
      imu_(new ImuProcessor),
      camera_(CreateCamera(options.calibration.camera)),
      visual_(new VIOManager(options.openmp_threads)) {
  if (!camera_) throw std::invalid_argument("Invalid camera calibration");
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> empty_map;
  map_.reset(new VoxelMapManager(options_.voxel_map, empty_map,
                                options_.openmp_threads));
#ifdef LIVO_ATLAS_HAS_OPENMP
  LOG(INFO) << "frontend.openmp_threads=" << options_.openmp_threads
            << " openmp_available=true";
#else
  LOG(INFO) << "frontend.openmp_threads=" << options_.openmp_threads
            << " openmp_available=false, using one thread";
#endif
  const auto& extrinsics = options_.calibration.imu_from_lidar;
  map_->extT_ = extrinsics.translation;
  map_->extR_ = extrinsics.rotation;
  filter_.setLeafSize(options_.surface_filter_size,
                      options_.surface_filter_size,
                      options_.surface_filter_size);

  const auto& visual = options_.visual;
  visual_->cam = camera_.get();
  visual_->grid_size = visual.grid_size;
  visual_->patch_size = visual.patch_size;
  visual_->outlier_threshold = visual.outlier_threshold;
  visual_->SetImuFromLidarExtrinsic(extrinsics.translation,
                                    extrinsics.rotation);
  visual_->SetLidarToCameraExtrinsic(options_.calibration.camera_from_lidar);
  visual_->state = &state_;
  visual_->state_propagat = &propagated_;
  visual_->max_iterations = visual.max_iterations;
  visual_->img_point_cov = visual.image_point_covariance;
  visual_->normal_en = visual.normal_enabled;
  visual_->inverse_composition_en = visual.inverse_composition;
  visual_->raycast_en = visual.raycast;
  visual_->grid_n_height = visual.grid_rows;
  visual_->patch_pyramid_level = visual.patch_pyramid_levels;
  visual_->exposure_estimate_en = visual.estimate_exposure;
  visual_->InitializeVio();

  const auto& imu = options_.imu;
  imu_->SetExtrinsic(extrinsics.translation, extrinsics.rotation);
  imu_->SetGyroscopeCovariance(
      Eigen::Vector3d::Constant(imu.gyroscope_covariance));
  imu_->SetAccelerometerCovariance(
      Eigen::Vector3d::Constant(imu.accelerometer_covariance));
  imu_->SetInverseExposureCovariance(imu.inverse_exposure_covariance);
  imu_->SetGyroscopeBiasCovariance(
      Eigen::Vector3d::Constant(imu.gyroscope_bias_covariance));
  imu_->SetAccelerometerBiasCovariance(
      Eigen::Vector3d::Constant(imu.accelerometer_bias_covariance));
  imu_->SetInitializationSampleCount(imu.initialization_samples);
  if (!imu.enabled) imu_->DisableImu();
  if (!imu.estimate_gravity) imu_->DisableGravityEstimation();
  if (!imu.estimate_bias) imu_->DisableBiasEstimation();
  if (!visual.estimate_exposure) imu_->DisableExposureEstimation();
}

Frontend::~Frontend() {
  // Visual objects can borrow map data; destroy them before the voxel roots.
  visual_.reset();
  for (const auto& entry : map_->voxel_map_) delete entry.second;
  map_->voxel_map_.clear();
}

FrontendResult Frontend::Process(const SynchronizedUpdate& update) {
  return Process(update, nullptr);
}

FrontendResult Frontend::Process(const SynchronizedUpdate& update,
                                 LioTiming* timing) {
  return Process(update, timing, nullptr);
}

FrontendResult Frontend::Process(const SynchronizedUpdate& update,
                                 LioTiming* lio_timing, VioTiming* vio_timing) {
  if (lio_timing) *lio_timing = {};
  if (vio_timing) *vio_timing = {};
  // VIO can replace the image header when resizing or converting to grayscale.
  cv::Mat image = update.image;
  return ProcessUpdate(update, image, lio_timing, vio_timing);
}

FrontendResult Frontend::Process(SynchronizedMeasurements* measurements) {
  assert(measurements != nullptr);
  if (measurements->updates.empty() ||
      measurements->update_kind == UpdateKind::kWaiting) {
    FrontendResult result;
    result.kind = measurements->update_kind;
    return result;
  }
  if (options_.imu.enabled && !imu_->imu_need_init &&
      measurements->update_kind == UpdateKind::kLidarInertial) {
    measurements->scan_cursor = 0;
  }
  const auto update = measurements->ToUpdate(options_.imu.enabled);
  const auto result =
      ProcessUpdate(update, measurements->updates.back().image, nullptr,
                    nullptr);
  measurements->last_lidar_update_time = result.timestamp;
  return result;
}

FrontendResult Frontend::ProcessUpdate(const SynchronizedUpdate& update,
                                       cv::Mat& image, LioTiming* lio_timing,
                                       VioTiming* vio_timing) {
  FrontendResult result;
  result.kind = update.kind;
  if (result.kind == UpdateKind::kWaiting) return result;
  if (!started_) {
    first_lidar_time_ = update.reference_time;
    imu_->first_lidar_time = first_lidar_time_;
    started_ = true;
    result.first_frame = true;
  }
  auto* timing = update.kind == UpdateKind::kVisual ? nullptr : lio_timing;
  auto* visual_timing =
      update.kind == UpdateKind::kVisual ? vio_timing : nullptr;
  const TicToc imu_timer(timing || visual_timing);
  estimate_time_ = imu_->Process(update, state_, undistorted_);
  const double imu_seconds = imu_timer.Toc() / 1000.0;
  result.imu_initialized = options_.imu.enabled && !imu_->imu_need_init;
  result.imu_diagnostics = imu_->diagnostics_;
  if (options_.align_gravity) AlignGravity();
  propagated_ = state_;
  map_->state_ = state_;
  map_->feats_undistort_ = undistorted_;
  result.timestamp = estimate_time_;
  result.relative_time = result.timestamp - first_lidar_time_;
  result.prediction = state_;
  result.undistorted_cloud = undistorted_;

  switch (result.kind) {
    case UpdateKind::kLidarInertial:
    case UpdateKind::kLidarOnly:
      result.updated = ProcessLidar(timing);
      if (result.updated) {
        cloud_timestamp_ = result.timestamp;
        if (timing) timing->imu_deskew_seconds = imu_seconds;
      }
      break;
    case UpdateKind::kVisual:
      result.updated =
          ProcessVisual(image, result.relative_time, visual_timing);
      if (result.updated && visual_timing) {
        visual_timing->imu_seconds = imu_seconds;
      }
      break;
    default:
      break;
  }
  result.estimate = state_;
  if (result.updated) {
    result.cloud_timestamp = cloud_timestamp_;
    if (result.kind == UpdateKind::kVisual) {
      result.image_timestamp = update.timestamp;
    }
    result.world_cloud = world_;
    CaptureOutput(&result);
    // Consumption belongs to the frontend, even if the caller skips output.
    if (result.kind == UpdateKind::kVisual) world_.reset(new PointCloud);
  }
  return result;
}

void Frontend::CaptureOutput(FrontendResult* result) {
  if (result->kind == UpdateKind::kVisual) {
    result->color_image = visual_->img_rgb;
    result->tracking_image = visual_->img_cp;
    const auto& pose = visual_->new_frame_->T_f_w_;
    result->camera_from_world_rotation = pose.unit_quaternion();
    result->camera_from_world_translation = pose.translation();
    result->debug_images = visual_->debug_images_;
    return;
  }
  if (options_.output_effective_points) {
    PointCloud::Ptr effective(new PointCloud(map_->ptpl_list_.size(), 1));
    for (std::size_t i = 0; i < map_->ptpl_list_.size(); ++i) {
      const auto& point = map_->ptpl_list_[i].point_w_;
      effective->points[i].x = point.x();
      effective->points[i].y = point.y();
      effective->points[i].z = point.z();
    }
    result->effective_cloud = effective;
  }
  if (options_.voxel_map.is_pub_plane_map_) {
    result->has_plane_visualization = true;
    result->planes = map_->GetVisualization();
  }
}

void Frontend::AlignGravity() {
  if (imu_->imu_need_init || gravity_aligned_) return;
  const Eigen::Vector3d vertical(0, 0, -1);
  const Eigen::Quaterniond rotation =
      Eigen::Quaterniond::FromTwoVectors(state_.gravity, vertical);
  const Eigen::Matrix3d world_from_initial = rotation.toRotationMatrix();
  state_.pos_end = world_from_initial * state_.pos_end;
  state_.rot_end = world_from_initial * state_.rot_end;
  state_.vel_end = world_from_initial * state_.vel_end;
  state_.gravity = world_from_initial * state_.gravity;
  gravity_aligned_ = true;
}

void Frontend::TransformLidarCloudToWorld(const PointCloud::Ptr& lidar_cloud,
                                         PointCloud* world_cloud) {
  PointCloud().swap(*world_cloud);
  world_cloud->reserve(lidar_cloud->size());
  const auto& extrinsics = options_.calibration.imu_from_lidar;
  for (const auto& point : lidar_cloud->points) {
    Eigen::Vector3d position(point.x, point.y, point.z);
    position = (state_.rot_end *
                    (extrinsics.rotation * position + extrinsics.translation) +
                state_.pos_end);
    Point transformed;
    transformed.x = position(0);
    transformed.y = position(1);
    transformed.z = position(2);
    transformed.intensity = point.intensity;
    world_cloud->points.push_back(transformed);
  }
}

bool Frontend::ProcessLidar(LioTiming* timing) {
  if (undistorted_->empty()) return false;
  TicToc timer(timing != nullptr);
  filter_.setInputCloud(undistorted_);
  filter_.filter(*downsampled_lidar_cloud_);
  map_->feats_down_body_ = downsampled_lidar_cloud_;
  TransformLidarCloudToWorld(downsampled_lidar_cloud_,
                            downsampled_world_cloud_.get());
  map_->feats_down_world_ = downsampled_world_cloud_;
  map_->feats_down_size_ = downsampled_lidar_cloud_->points.size();
  if (timing) {
    timing->cloud_preparation_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }
  if (!map_initialized_) {
    map_initialized_ = true;
    map_->BuildVoxelMap();
    if (timing) {
      timing->map_build_seconds = timer.Toc() / 1000.0;
      timer.Tic();
    }
  }
  map_->EstimateState(propagated_, timing ? &timing->estimation : nullptr);
  state_ = map_->state_;
  points_ = map_->pv_list_;
  if (timing) {
    timing->state_estimation_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }

  PointCloud::Ptr world_lidar(new PointCloud);
  TransformLidarCloudToWorld(downsampled_lidar_cloud_, world_lidar.get());
  const auto& extrinsics = options_.calibration.imu_from_lidar;
  for (std::size_t i = 0; i < world_lidar->points.size(); ++i) {
    const auto& point = world_lidar->points[i];
    map_->pv_list_[i].point_w << point.x, point.y, point.z;
    Eigen::Matrix3d cross = map_->cross_mat_list_[i];
    Eigen::Matrix3d variance = map_->body_cov_list_[i];
    variance = (state_.rot_end * extrinsics.rotation) * variance *
                   (state_.rot_end * extrinsics.rotation).transpose() +
               (-cross) * state_.cov.block<3, 3>(0, 0) * (-cross).transpose() +
               state_.cov.block<3, 3>(3, 3);
    map_->pv_list_[i].var = variance;
  }
  map_->UpdateVoxelMap(map_->pv_list_);
  points_ = map_->pv_list_;
  if (map_->config_setting_.map_sliding_en) map_->SlideMap();
  if (timing) {
    timing->map_update_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }

  const PointCloud::Ptr input =
      options_.dense_cloud ? undistorted_ : downsampled_lidar_cloud_;
  PointCloud::Ptr world(new PointCloud(input->size(), 1));
  for (std::size_t i = 0; i < input->size(); ++i) {
    const auto& point = input->points[i];
    const Eigen::Vector3d body(point.x, point.y, point.z);
    const Eigen::Vector3d global(
        state_.rot_end * (extrinsics.rotation * body + extrinsics.translation) +
        state_.pos_end);
    auto& transformed = world->points[i];
    transformed.x = global(0);
    transformed.y = global(1);
    transformed.z = global(2);
    transformed.intensity = point.intensity;
  }
  world_ = world;
  if (timing) timing->cloud_preparation_seconds += timer.Toc() / 1000.0;
  return true;
}

bool Frontend::ProcessVisual(cv::Mat& image, double relative_time,
                             VioTiming* timing) {
  if (world_->empty()) return false;
  visual_->plot_flag = std::fabs(relative_time - options_.visual.plot_time) <
                       (options_.visual.plot_frame_count / 2 * 0.1);
  visual_->ProcessFrame(image, points_, map_->voxel_map_, relative_time, timing);
  return true;
}

double Frontend::estimate_time() const { return estimate_time_; }

const FilterState& Frontend::state() const { return state_; }

bool Frontend::imu_needs_initialization() const { return imu_->imu_need_init; }

double Frontend::imu_mean_acceleration_norm() const {
  if (!options_.imu.enabled || imu_->imu_need_init) return 0;
  return imu_->IMU_mean_acc_norm;
}

}  // namespace livo_atlas
