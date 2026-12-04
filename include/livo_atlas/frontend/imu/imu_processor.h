/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIVO_ATLAS_FRONTEND_IMU_IMU_PROCESSOR_H_
#define LIVO_ATLAS_FRONTEND_IMU_IMU_PROCESSOR_H_

#include <Eigen/Eigen>
#include <vector>

#include "livo_atlas/common/filter_state.h"
#include "livo_atlas/common/math_types.h"
#include "livo_atlas/common/so3_math.h"
#include "livo_atlas/frontend/diagnostics.h"
#include "livo_atlas/frontend/imu/pose6d.h"
#include "livo_atlas/frontend/synchronized_measurements.h"
#include "livo_atlas/sensor/point_types.h"

namespace livo_atlas {

/// *************IMU Process and undistortion
class ImuProcessor {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcessor();
  ~ImuProcessor();

  void Reset();
  void SetExtrinsic(const Vector3d &transl, const Matrix3d &rot);
  void SetExtrinsic(const Vector3d &transl);
  void SetExtrinsic(const Eigen::Matrix<double, (4), (4)> &T);
  void SetGyroscopeCovariance(const Vector3d &scaler);
  void SetAccelerometerCovariance(const Vector3d &scaler);
  void SetGyroscopeBiasCovariance(const Vector3d &b_g);
  void SetAccelerometerBiasCovariance(const Vector3d &b_a);
  void SetInverseExposureCovariance(const double &inv_expo);
  void SetInitializationSampleCount(int sample_count);
  void DisableImu();
  void DisableGravityEstimation();
  void DisableBiasEstimation();
  void DisableExposureEstimation();
  // Returns the estimate time reached by this update.
  double Process(const SynchronizedUpdate& update, FilterState& state,
                 PointCloud::Ptr undistorted_cloud);
  void Process(SynchronizedMeasurements& measurements, FilterState& state,
               PointCloud::Ptr undistorted_cloud);
  void UndistortCloud(SynchronizedMeasurements &lidar_meas,
                      FilterState &state_inout, PointCloud &pcl_out);

  std::vector<livo_atlas::ImuDiagnostic> diagnostics_;
  double IMU_mean_acc_norm;
  Vector3d unbiased_gyr;

  Vector3d cov_acc;
  Vector3d cov_gyr;
  Vector3d cov_bias_gyr;
  Vector3d cov_bias_acc;
  double cov_inv_expo;
  double first_lidar_time;
  bool imu_time_init = false;
  bool imu_need_init = true;
  Matrix3d Eye3d;
  Vector3d Zero3d;
  int lidar_type = kLivox;

 private:
  void InitializeImu(const std::vector<Imu>& samples, FilterState& state,
                     int& sample_count);
  double PredictWithoutImu(const SynchronizedUpdate& update, FilterState& state,
                           PointCloud& cloud);
  double PropagateAndUndistort(const SynchronizedUpdate& update,
                              FilterState& state, PointCloud& cloud);
  PointCloud cloud_to_undistort_;
  livo_atlas::Imu last_imu_;
  PointCloud::Ptr undistorted_cloud_;
  std::vector<Pose6D> imu_poses_;
  Matrix3d imu_from_lidar_rotation_;
  Vector3d imu_from_lidar_translation_;
  Vector3d mean_acceleration_;
  Vector3d mean_angular_velocity_;
  Vector3d last_angular_velocity_;
  Vector3d last_world_acceleration_;
  double last_propagation_end_time_ = 0.0;
  double last_scan_time_;
  int initialization_sample_count_ = 1;
  int initialization_sample_limit_ = 20;
  bool is_first_frame_ = true;
  bool imu_enabled_ = true;
  bool estimate_gravity_ = true;
  bool estimate_imu_bias_ = true;
  bool estimate_exposure_ = true;
};

}  // namespace livo_atlas

#endif
