/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "livo_atlas/frontend/imu/imu_processor.h"

#include <algorithm>
#include <deque>
#include <ostream>

#include "livo_atlas/frontend/frontend_options.h"

namespace livo_atlas {

namespace {
bool TimeLess(const Point &first, const Point &second) {
  return PointTimeOffsetMs(first) < PointTimeOffsetMs(second);
}
}  // namespace

ImuProcessor::ImuProcessor()
    : Eye3d(Matrix3d::Identity()),
      Zero3d(0, 0, 0),
      is_first_frame_(true),
      imu_need_init(true) {
  initialization_sample_count_ = 1;
  cov_acc = Vector3d(0.1, 0.1, 0.1);
  cov_gyr = Vector3d(0.1, 0.1, 0.1);
  constexpr ImuOptions kDefaults;
  cov_bias_gyr = Vector3d::Constant(kDefaults.gyroscope_bias_covariance);
  cov_bias_acc = Vector3d::Constant(kDefaults.accelerometer_bias_covariance);
  cov_inv_expo = 0.2;
  mean_acceleration_ = Vector3d(0, 0, -1.0);
  mean_angular_velocity_ = Vector3d(0, 0, 0);
  last_angular_velocity_ = Zero3d;
  last_world_acceleration_ = Zero3d;
  imu_from_lidar_translation_ = Zero3d;
  imu_from_lidar_rotation_ = Eye3d;
  last_imu_ = {};
}

ImuProcessor::~ImuProcessor() {}

void ImuProcessor::Reset() {
  mean_acceleration_ = Vector3d(0, 0, -1.0);
  mean_angular_velocity_ = Vector3d(0, 0, 0);
  last_angular_velocity_ = Zero3d;
  imu_need_init = true;
  initialization_sample_count_ = 1;
  imu_poses_.clear();
  last_imu_ = {};
  state_time_.reset();
}

void ImuProcessor::DisableImu() {
  imu_enabled_ = false;
  imu_need_init = false;
}

void ImuProcessor::DisableGravityEstimation() { estimate_gravity_ = false; }

void ImuProcessor::DisableBiasEstimation() { estimate_imu_bias_ = false; }

void ImuProcessor::DisableExposureEstimation() { estimate_exposure_ = false; }

void ImuProcessor::SetExtrinsic(const Eigen::Matrix<double, (4), (4)> &T) {
  imu_from_lidar_translation_ = T.block<3, 1>(0, 3);
  imu_from_lidar_rotation_ = T.block<3, 3>(0, 0);
}

void ImuProcessor::SetExtrinsic(const Vector3d &transl) {
  imu_from_lidar_translation_ = transl;
  imu_from_lidar_rotation_.setIdentity();
}

void ImuProcessor::SetExtrinsic(const Vector3d &transl, const Matrix3d &rot) {
  imu_from_lidar_translation_ = transl;
  imu_from_lidar_rotation_ = rot;
}

void ImuProcessor::SetGyroscopeCovariance(const Vector3d &scaler) {
  cov_gyr = scaler;
}

void ImuProcessor::SetAccelerometerCovariance(const Vector3d &scaler) {
  cov_acc = scaler;
}

void ImuProcessor::SetGyroscopeBiasCovariance(const Vector3d &b_g) {
  cov_bias_gyr = b_g;
}

void ImuProcessor::SetInverseExposureCovariance(const double &inv_expo) {
  cov_inv_expo = inv_expo;
}

void ImuProcessor::SetAccelerometerBiasCovariance(const Vector3d &b_a) {
  cov_bias_acc = b_a;
}

void ImuProcessor::SetInitializationSampleCount(int sample_count) {
  initialization_sample_limit_ = sample_count;
}

void ImuProcessor::InitializeImu(const std::vector<Imu>& samples,
                                FilterState& state_inout, int& sample_count) {
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  Vector3d cur_acc, cur_gyr;

  if (is_first_frame_) {
    Reset();
    sample_count = 1;
    is_first_frame_ = false;
    const auto &imu_acc = samples.front().linear_acceleration;
    const auto &angular_velocity = samples.front().angular_velocity;
    mean_acceleration_ << imu_acc.x(), imu_acc.y(), imu_acc.z();
    mean_angular_velocity_ << angular_velocity.x(), angular_velocity.y(),
        angular_velocity.z();
  }

  for (const auto &imu : samples) {
    const auto &imu_acc = imu.linear_acceleration;
    const auto &angular_velocity = imu.angular_velocity;
    cur_acc << imu_acc.x(), imu_acc.y(), imu_acc.z();
    cur_gyr << angular_velocity.x(), angular_velocity.y(), angular_velocity.z();

    mean_acceleration_ += (cur_acc - mean_acceleration_) / sample_count;
    mean_angular_velocity_ += (cur_gyr - mean_angular_velocity_) / sample_count;
    ++sample_count;
  }
  IMU_mean_acc_norm = mean_acceleration_.norm();
  state_inout.gravity = -mean_acceleration_ / mean_acceleration_.norm() *
                        kGravityMetersPerSecondSquared;
  state_inout.rot_end =
      Eye3d;  // Exp(mean_acceleration_.cross(V3D(0, 0, -1 / scale_gravity)));
  state_inout.bias_g = Zero3d;  // mean_angular_velocity_;

  last_imu_ = samples.back();
  state_time_ = last_imu_.timestamp;
  last_angular_velocity_ = last_imu_.angular_velocity - state_inout.bias_g;
  last_world_acceleration_ =
      state_inout.rot_end *
          (last_imu_.linear_acceleration * kGravityMetersPerSecondSquared /
               IMU_mean_acc_norm -
           state_inout.bias_a) +
      state_inout.gravity;
}

double ImuProcessor::PredictWithoutImu(const SynchronizedUpdate& update,
                                      FilterState& state_inout,
                                      PointCloud& pcl_out) {
  pcl_out = *update.cloud;
  std::sort(pcl_out.points.begin(), pcl_out.points.end(), TimeLess);
  const double start_time = state_time_.value_or(update.scan_start_time);
  const double end_time = update.timestamp;
  const double dt = end_time - start_time;
  const auto first_covered =
      std::find_if(pcl_out.begin(), pcl_out.end(), [&](const Point &point) {
        return update.scan_start_time + PointTimeOffsetMs(point) / 1000.0 >=
               start_time;
      });
  pcl_out.points.erase(pcl_out.begin(), first_covered);
  pcl_out.width = pcl_out.size();
  pcl_out.height = 1;

  Eigen::Matrix<double, (kStateDimension), (kStateDimension)> F_x, cov_w;

  /* covariance propagation */
  // M3D acc_avr_skew;
  Matrix3d Exp_f = Exp(state_inout.bias_g, dt);

  F_x.setIdentity();
  cov_w.setZero();

  F_x.block<3, 3>(0, 0) = Exp(state_inout.bias_g, -dt);
  F_x.block<3, 3>(0, 10) = Eye3d * dt;
  F_x.block<3, 3>(3, 7) = Eye3d * dt;
  // F_x.block<3, 3>(6, 0)  = - R_imu * acc_avr_skew * dt;
  // F_x.block<3, 3>(6, 12) = - R_imu * dt;
  // F_x.block<3, 3>(6, 15) = Eye3d * dt;

  cov_w.block<3, 3>(10, 10).diagonal() =
      cov_gyr * dt * dt;  // for omega in constant model
  cov_w.block<3, 3>(7, 7).diagonal() =
      cov_acc * dt * dt;  // for velocity in constant model
  // cov_w.block<3, 3>(6, 6) =
  //     R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
  // cov_w.block<3, 3>(9, 9).diagonal() =
  //     cov_bias_gyr * dt * dt; // bias gyro covariance
  // cov_w.block<3, 3>(12, 12).diagonal() =
  //     cov_bias_acc * dt * dt; // bias acc covariance

  //           << std::endl;
  state_inout.cov = F_x * state_inout.cov * F_x.transpose() + cov_w;
  //           << std::endl;
  state_inout.rot_end = state_inout.rot_end * Exp_f;
  state_inout.pos_end = state_inout.pos_end + state_inout.vel_end * dt;

  if (lidar_type != kDepthCamera) {
    for (auto &point : pcl_out) {
      const double dt_j = end_time - (update.scan_start_time +
                                      PointTimeOffsetMs(point) / 1000.0);
      Matrix3d R_jk(Exp(state_inout.bias_g, -dt_j));
      Vector3d P_j(point.x, point.y, point.z);
      // Using rotation and translation to un-distort points
      Vector3d p_jk;
      p_jk = -state_inout.rot_end.transpose() * state_inout.vel_end * dt_j;

      Vector3d P_compensate = R_jk * P_j + p_jk;

      /// save Undistorted points and their rotation
      point.x = P_compensate(0);
      point.y = P_compensate(1);
      point.z = P_compensate(2);
    }
  }
  return end_time;
}

double ImuProcessor::PropagateAndUndistort(const SynchronizedUpdate& update,
                                         FilterState& state_inout,
                                         PointCloud& pcl_out) {
  pcl_out.clear();
  const double start_time = state_time_.value_or(update.reference_time);
  if (update.timestamp <= start_time) return start_time;

  std::vector<Imu> samples;
  samples.reserve(update.imu.size() + 1);
  samples.push_back(last_imu_);
  samples.insert(samples.end(), update.imu.begin(), update.imu.end());
  imu_poses_.clear();
  imu_poses_.push_back(MakePose6D(start_time - update.reference_time,
                                  last_world_acceleration_,
                                  last_angular_velocity_, state_inout.vel_end,
                                  state_inout.pos_end, state_inout.rot_end));

  Vector3d acc_imu = last_world_acceleration_;
  Vector3d angvel_avr = last_angular_velocity_;
  Vector3d vel_imu = state_inout.vel_end, pos_imu = state_inout.pos_end;
  Matrix3d R_imu = state_inout.rot_end;
  Eigen::Matrix<double, kStateDimension, kStateDimension> F_x, cov_w;
  double reached_time = start_time;
  const auto integrate = [&](const Imu &head, const Imu &tail,
                             double end_time) {
    if (end_time <= reached_time) return;
    const double dt = end_time - reached_time;
    angvel_avr = 0.5 * (head.angular_velocity + tail.angular_velocity);
    Vector3d acc_avr =
        0.5 * (head.linear_acceleration + tail.linear_acceleration);
    diagnostics_.push_back(
        {reached_time - first_lidar_time, angvel_avr, acc_avr});
    angvel_avr -= state_inout.bias_g;
    acc_avr = acc_avr * kGravityMetersPerSecondSquared / IMU_mean_acc_norm -
              state_inout.bias_a;
    /* covariance propagation */
    Matrix3d acc_avr_skew;
    Matrix3d Exp_f = Exp(angvel_avr, dt);
    acc_avr_skew << 0.0, -acc_avr[2], acc_avr[1], acc_avr[2], 0.0, -acc_avr[0],
        -acc_avr[1], acc_avr[0], 0.0;

    F_x.setIdentity();
    cov_w.setZero();

    F_x.block<3, 3>(0, 0) = Exp(angvel_avr, -dt);
    if (estimate_imu_bias_) F_x.block<3, 3>(0, 10) = -Eye3d * dt;
    F_x.block<3, 3>(3, 7) = Eye3d * dt;
    F_x.block<3, 3>(7, 0) = -R_imu * acc_avr_skew * dt;
    if (estimate_imu_bias_) F_x.block<3, 3>(7, 13) = -R_imu * dt;
    if (estimate_gravity_) F_x.block<3, 3>(7, 16) = Eye3d * dt;

    if (estimate_exposure_) cov_w(6, 6) = cov_inv_expo * dt * dt;
    cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr * dt * dt;
    cov_w.block<3, 3>(7, 7) =
        R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
    cov_w.block<3, 3>(10, 10).diagonal() =
        cov_bias_gyr * dt * dt;  // bias gyro covariance
    cov_w.block<3, 3>(13, 13).diagonal() =
        cov_bias_acc * dt * dt;  // bias acc covariance

    state_inout.cov = F_x * state_inout.cov * F_x.transpose() + cov_w;

    /* propogation of IMU attitude */
    R_imu = R_imu * Exp_f;

    /* Specific acceleration (global frame) of IMU */
    acc_imu = R_imu * acc_avr + state_inout.gravity;

    /* propogation of IMU */
    pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;

    /* velocity of IMU */
    vel_imu = vel_imu + acc_imu * dt;

    /* save the poses at each IMU measurements */
    last_angular_velocity_ = angvel_avr;
    last_world_acceleration_ = acc_imu;

    reached_time = end_time;
    imu_poses_.push_back(MakePose6D(end_time - update.reference_time, acc_imu,
                                    angvel_avr, vel_imu, pos_imu, R_imu));
  };
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (samples[i].timestamp <= start_time) continue;
    const double end_time = std::min(samples[i].timestamp, update.timestamp);
    integrate(samples[i - 1], samples[i], end_time);
    if (reached_time >= update.timestamp) break;
  }
  // A cut can fall between IMU samples. Continue the last measurement to it.
  if (reached_time < update.timestamp) {
    integrate(samples.back(), samples.back(), update.timestamp);
  }
  state_inout.vel_end = vel_imu;
  state_inout.rot_end = R_imu;
  state_inout.pos_end = pos_imu;
  if (!imu_time_init) {
    state_inout.inv_expo_time = 1;
    imu_time_init = true;
  }
  last_imu_ = samples.back();
  state_time_ = update.timestamp;

  if (update.kind != UpdateKind::kLidarInertial) return *state_time_;
  const Matrix3d lidar_from_world =
      imu_from_lidar_rotation_.transpose() * state_inout.rot_end.transpose();
  const Vector3d translation =
      imu_from_lidar_rotation_.transpose() * imu_from_lidar_translation_;
  std::size_t pose_index = 0;
  pcl_out.reserve(update.cloud->size());
  for (auto point : *update.cloud) {
    const double offset = PointTimeOffsetMs(point) / 1000.0;
    const double point_time = update.reference_time + offset;
    // Earlier points have no motion coverage in this update.
    // Compare absolute times: subtracting a Unix epoch can move a 2 ms
    // boundary.
    if (point_time < start_time) continue;
    while (pose_index + 1 < imu_poses_.size() &&
           update.reference_time + imu_poses_[pose_index + 1].offset_time <
               point_time)
      ++pose_index;
    const Pose6D &head = imu_poses_[pose_index];
    const Pose6D &tail =
        imu_poses_[std::min(pose_index + 1, imu_poses_.size() - 1)];
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
        rotation(head.rot);
    const Eigen::Map<const Vector3d> position(head.pos), velocity(head.vel);
    const Eigen::Map<const Vector3d> acceleration(tail.acc),
        angular_velocity(tail.gyr);
    const double dt = point_time - (update.reference_time + head.offset_time);
    const Vector3d point_in_imu =
        imu_from_lidar_rotation_ * Vector3d(point.x, point.y, point.z) +
        imu_from_lidar_translation_;
    const Vector3d compensated =
        lidar_from_world *
            (rotation * Exp(Vector3d(angular_velocity), dt) * point_in_imu +
             position + velocity * dt + 0.5 * acceleration * dt * dt -
             state_inout.pos_end) -
        translation;
    point.x = compensated.x();
    point.y = compensated.y();
    point.z = compensated.z();
    pcl_out.push_back(point);
  }
  imu_poses_.clear();
  return *state_time_;
}

double ImuProcessor::Process(const SynchronizedUpdate& update,
                             FilterState& state,
                             PointCloud::Ptr undistorted_cloud) {
  diagnostics_.clear();
  if (!imu_enabled_) {
    if (state_time_ && update.timestamp <= *state_time_) {
      undistorted_cloud->clear();
      return *state_time_;
    }
    state_time_ = PredictWithoutImu(update, state, *undistorted_cloud);
    return *state_time_;
  }
  if (imu_need_init) {
    if (!update.imu.empty()) {
      InitializeImu(update.imu, state, initialization_sample_count_);
      imu_need_init =
          initialization_sample_count_ <= initialization_sample_limit_;
    }
    undistorted_cloud->clear();
    return state_time_.value_or(update.reference_time);
  }
  return PropagateAndUndistort(update, state, *undistorted_cloud);
}

}  // namespace livo_atlas
