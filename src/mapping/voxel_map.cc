/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "livo_atlas/mapping/voxel_map.h"

#include <Eigen/Dense>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "livo_atlas/common/tic_toc.h"

namespace livo_atlas {

void ComputeBodyCovariance(Eigen::Vector3d &pb, const float range_inc,
                           const float degree_inc, Eigen::Matrix3d &cov) {
  if (pb[2] == 0) pb[2] = 0.0001;
  float range = std::sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2]);
  float range_var = range_inc * range_inc;
  Eigen::Matrix2d direction_var;
  direction_var << std::pow(std::sin(DEG2RAD(degree_inc)), 2), 0, 0,
      std::pow(std::sin(DEG2RAD(degree_inc)), 2);
  Eigen::Vector3d direction(pb);
  direction.normalize();
  Eigen::Matrix3d direction_hat;
  direction_hat << 0, -direction(2), direction(1), direction(2), 0,
      -direction(0), -direction(1), direction(0), 0;
  Eigen::Vector3d base_vector1(1, 1,
                               -(direction(0) + direction(1)) / direction(2));
  base_vector1.normalize();
  Eigen::Vector3d base_vector2 = base_vector1.cross(direction);
  base_vector2.normalize();
  Eigen::Matrix<double, 3, 2> N;
  N << base_vector1(0), base_vector2(0), base_vector1(1), base_vector2(1),
      base_vector1(2), base_vector2(2);
  Eigen::Matrix<double, 3, 2> A = range * direction_hat * N;
  cov = direction * range_var * direction.transpose() +
        A * direction_var * A.transpose();
}

void VoxelOctreeNode::InitializePlane(
    const std::vector<PointWithCovariance> &points, VoxelPlane *plane) {
  plane->plane_var_ = Eigen::Matrix<double, 6, 6>::Zero();
  plane->covariance_ = Eigen::Matrix3d::Zero();
  plane->center_ = Eigen::Vector3d::Zero();
  plane->normal_ = Eigen::Vector3d::Zero();
  plane->points_size_ = points.size();
  plane->radius_ = 0;
  for (auto pv : points) {
    plane->covariance_ += pv.point_w * pv.point_w.transpose();
    plane->center_ += pv.point_w;
  }
  plane->center_ = plane->center_ / plane->points_size_;
  plane->covariance_ = plane->covariance_ / plane->points_size_ -
                       plane->center_ * plane->center_.transpose();
  Eigen::EigenSolver<Eigen::Matrix3d> es(plane->covariance_);
  Eigen::Matrix3cd evecs = es.eigenvectors();
  Eigen::Vector3cd evals = es.eigenvalues();
  Eigen::Vector3d evalsReal;
  evalsReal = evals.real();
  Eigen::Matrix3f::Index evalsMin, evalsMax;
  evalsReal.rowwise().sum().minCoeff(&evalsMin);
  evalsReal.rowwise().sum().maxCoeff(&evalsMax);
  int evalsMid = 3 - evalsMin - evalsMax;
  Eigen::Vector3d evecMin = evecs.real().col(evalsMin);
  Eigen::Vector3d evecMid = evecs.real().col(evalsMid);
  Eigen::Vector3d evecMax = evecs.real().col(evalsMax);
  Eigen::Matrix3d J_Q;
  J_Q << 1.0 / plane->points_size_, 0, 0, 0, 1.0 / plane->points_size_, 0, 0, 0,
      1.0 / plane->points_size_;
  // && evalsReal(evalsMid) > 0.05
  //&& evalsReal(evalsMid) > 0.01
  if (evalsReal(evalsMin) < max_plane_normal_variance_) {
    for (int i = 0; i < points.size(); i++) {
      Eigen::Matrix<double, 6, 3> J;
      Eigen::Matrix3d F;
      for (int m = 0; m < 3; m++) {
        if (m != (int)evalsMin) {
          Eigen::Matrix<double, 1, 3> F_m =
              (points[i].point_w - plane->center_).transpose() /
              ((plane->points_size_) * (evalsReal[evalsMin] - evalsReal[m])) *
              (evecs.real().col(m) * evecs.real().col(evalsMin).transpose() +
               evecs.real().col(evalsMin) * evecs.real().col(m).transpose());
          F.row(m) = F_m;
        } else {
          Eigen::Matrix<double, 1, 3> F_m;
          F_m << 0, 0, 0;
          F.row(m) = F_m;
        }
      }
      J.block<3, 3>(0, 0) = evecs.real() * F;
      J.block<3, 3>(3, 0) = J_Q;
      plane->plane_var_ += J * points[i].var * J.transpose();
    }

    plane->normal_ << evecs.real()(0, evalsMin), evecs.real()(1, evalsMin),
        evecs.real()(2, evalsMin);
    plane->y_normal_ << evecs.real()(0, evalsMid), evecs.real()(1, evalsMid),
        evecs.real()(2, evalsMid);
    plane->x_normal_ << evecs.real()(0, evalsMax), evecs.real()(1, evalsMax),
        evecs.real()(2, evalsMax);
    plane->min_eigen_value_ = evalsReal(evalsMin);
    plane->mid_eigen_value_ = evalsReal(evalsMid);
    plane->max_eigen_value_ = evalsReal(evalsMax);
    plane->radius_ = std::sqrt(evalsReal(evalsMax));
    plane->d_ = -(plane->normal_(0) * plane->center_(0) +
                  plane->normal_(1) * plane->center_(1) +
                  plane->normal_(2) * plane->center_(2));
    plane->is_plane_ = true;
    plane->is_update_ = true;
    if (!plane->is_init_) {
      plane->id_ = voxel_plane_id;
      voxel_plane_id++;
      plane->is_init_ = true;
    }
  } else {
    plane->is_update_ = true;
    plane->is_plane_ = false;
  }
}

void VoxelOctreeNode::InitializeOctree() {
  if (temp_points_.size() > points_size_threshold_) {
    InitializePlane(temp_points_, plane_ptr_);
    if (plane_ptr_->is_plane_ == true) {
      octo_state_ = 0;
      // new added
      if (temp_points_.size() > max_points_num_) {
        update_enable_ = false;
        std::vector<PointWithCovariance>().swap(temp_points_);
        new_points_ = 0;
      }
    } else {
      octo_state_ = 1;
      SplitOctreeNode();
    }
    init_octo_ = true;
    new_points_ = 0;
  }
}

void VoxelOctreeNode::SplitOctreeNode() {
  if (layer_ >= max_layer_) {
    octo_state_ = 0;
    return;
  }
  for (std::size_t i = 0; i < temp_points_.size(); i++) {
    int xyz[3] = {0, 0, 0};
    if (temp_points_[i].point_w[0] > voxel_center_[0]) {
      xyz[0] = 1;
    }
    if (temp_points_[i].point_w[1] > voxel_center_[1]) {
      xyz[1] = 1;
    }
    if (temp_points_[i].point_w[2] > voxel_center_[2]) {
      xyz[2] = 1;
    }
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] == nullptr) {
      leaves_[leafnum] = new VoxelOctreeNode(
          max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_,
          max_plane_normal_variance_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] =
          voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] =
          voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] =
          voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
    }
    leaves_[leafnum]->temp_points_.push_back(temp_points_[i]);
    leaves_[leafnum]->new_points_++;
  }
  for (uint i = 0; i < 8; i++) {
    if (leaves_[i] != nullptr) {
      if (leaves_[i]->temp_points_.size() >
          leaves_[i]->points_size_threshold_) {
        InitializePlane(leaves_[i]->temp_points_, leaves_[i]->plane_ptr_);
        if (leaves_[i]->plane_ptr_->is_plane_) {
          leaves_[i]->octo_state_ = 0;
          // new added
          if (leaves_[i]->temp_points_.size() > leaves_[i]->max_points_num_) {
            leaves_[i]->update_enable_ = false;
            std::vector<PointWithCovariance>().swap(leaves_[i]->temp_points_);
            new_points_ = 0;
          }
        } else {
          leaves_[i]->octo_state_ = 1;
          leaves_[i]->SplitOctreeNode();
        }
        leaves_[i]->init_octo_ = true;
        leaves_[i]->new_points_ = 0;
      }
    }
  }
}

void VoxelOctreeNode::Update(const PointWithCovariance &pv) {
  if (!init_octo_) {
    new_points_++;
    temp_points_.push_back(pv);
    if (temp_points_.size() > points_size_threshold_) {
      InitializeOctree();
    }
  } else {
    if (plane_ptr_->is_plane_) {
      if (update_enable_) {
        new_points_++;
        temp_points_.push_back(pv);
        if (new_points_ > update_size_threshold_) {
          InitializePlane(temp_points_, plane_ptr_);
          new_points_ = 0;
        }
        if (temp_points_.size() >= max_points_num_) {
          update_enable_ = false;
          std::vector<PointWithCovariance>().swap(temp_points_);
          new_points_ = 0;
        }
      }
    } else {
      if (layer_ < max_layer_) {
        int xyz[3] = {0, 0, 0};
        if (pv.point_w[0] > voxel_center_[0]) {
          xyz[0] = 1;
        }
        if (pv.point_w[1] > voxel_center_[1]) {
          xyz[1] = 1;
        }
        if (pv.point_w[2] > voxel_center_[2]) {
          xyz[2] = 1;
        }
        int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
        if (leaves_[leafnum] != nullptr) {
          leaves_[leafnum]->Update(pv);
        } else {
          leaves_[leafnum] = new VoxelOctreeNode(
              max_layer_, layer_ + 1, layer_init_num_[layer_ + 1],
              max_points_num_, max_plane_normal_variance_);
          leaves_[leafnum]->layer_init_num_ = layer_init_num_;
          leaves_[leafnum]->voxel_center_[0] =
              voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[1] =
              voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
          leaves_[leafnum]->voxel_center_[2] =
              voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
          leaves_[leafnum]->quater_length_ = quater_length_ / 2;
          leaves_[leafnum]->Update(pv);
        }
      } else {
        if (update_enable_) {
          new_points_++;
          temp_points_.push_back(pv);
          if (new_points_ > update_size_threshold_) {
            InitializePlane(temp_points_, plane_ptr_);
            new_points_ = 0;
          }
          if (temp_points_.size() > max_points_num_) {
            update_enable_ = false;
            std::vector<PointWithCovariance>().swap(temp_points_);
            new_points_ = 0;
          }
        }
      }
    }
  }
}

VoxelOctreeNode *VoxelOctreeNode::FindCorrespondence(Eigen::Vector3d pw) {
  if (!init_octo_ || plane_ptr_->is_plane_ || (layer_ >= max_layer_))
    return this;

  int xyz[3] = {0, 0, 0};
  xyz[0] = pw[0] > voxel_center_[0] ? 1 : 0;
  xyz[1] = pw[1] > voxel_center_[1] ? 1 : 0;
  xyz[2] = pw[2] > voxel_center_[2] ? 1 : 0;
  int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];

  return (leaves_[leafnum] != nullptr)
             ? leaves_[leafnum]->FindCorrespondence(pw)
             : this;
}

VoxelOctreeNode *VoxelOctreeNode::Insert(const PointWithCovariance &pv) {
  if ((!init_octo_) || (init_octo_ && plane_ptr_->is_plane_) ||
      (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ >= max_layer_))) {
    new_points_++;
    temp_points_.push_back(pv);
    return this;
  }

  if (init_octo_ && (!plane_ptr_->is_plane_) && (layer_ < max_layer_)) {
    int xyz[3] = {0, 0, 0};
    xyz[0] = pv.point_w[0] > voxel_center_[0] ? 1 : 0;
    xyz[1] = pv.point_w[1] > voxel_center_[1] ? 1 : 0;
    xyz[2] = pv.point_w[2] > voxel_center_[2] ? 1 : 0;
    int leafnum = 4 * xyz[0] + 2 * xyz[1] + xyz[2];
    if (leaves_[leafnum] != nullptr) {
      return leaves_[leafnum]->Insert(pv);
    } else {
      leaves_[leafnum] = new VoxelOctreeNode(
          max_layer_, layer_ + 1, layer_init_num_[layer_ + 1], max_points_num_,
          max_plane_normal_variance_);
      leaves_[leafnum]->layer_init_num_ = layer_init_num_;
      leaves_[leafnum]->voxel_center_[0] =
          voxel_center_[0] + (2 * xyz[0] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[1] =
          voxel_center_[1] + (2 * xyz[1] - 1) * quater_length_;
      leaves_[leafnum]->voxel_center_[2] =
          voxel_center_[2] + (2 * xyz[2] - 1) * quater_length_;
      leaves_[leafnum]->quater_length_ = quater_length_ / 2;
      return leaves_[leafnum]->Insert(pv);
    }
  }
  return nullptr;
}

void VoxelMapManager::EstimateState(FilterState& state_propagat) {
  EstimateState(state_propagat, nullptr);
}

void VoxelMapManager::EstimateState(FilterState& state_propagat,
                                    LioEstimationTiming* timing) {
  if (timing) *timing = {};
  TicToc timer(timing != nullptr);
  cross_mat_list_.clear();
  cross_mat_list_.reserve(feats_down_size_);
  body_cov_list_.clear();
  body_cov_list_.reserve(feats_down_size_);

  // The rotational contribution stays fixed until the final filter update.
  const Matrix3d rotation_covariance = state_.cov.block<3, 3>(0, 0);
  std::vector<Matrix3d> rotation_covariances;
  rotation_covariances.reserve(feats_down_body_->size());

  for (std::size_t i = 0; i < feats_down_body_->size(); i++) {
    Vector3d point_this(feats_down_body_->points[i].x,
                        feats_down_body_->points[i].y,
                        feats_down_body_->points[i].z);
    if (point_this[2] == 0) {
      point_this[2] = 0.001;
    }
    Matrix3d var;
    ComputeBodyCovariance(point_this, config_setting_.dept_err_,
                          config_setting_.beam_err_, var);
    body_cov_list_.push_back(var);
    point_this = extR_ * point_this + extT_;
    Matrix3d point_crossmat;
    point_crossmat << 0.0, -point_this[2], point_this[1], point_this[2], 0.0,
        -point_this[0], -point_this[1], point_this[0], 0.0;
    cross_mat_list_.push_back(point_crossmat);
    rotation_covariances.emplace_back(
        (-point_crossmat) * rotation_covariance * (-point_crossmat.transpose()));
  }

  // Reuse storage, reconstructing points so normals and scratch fields reset.
  pv_list_.clear();
  pv_list_.resize(feats_down_size_);

  // Root iterators stay valid across iterations of this estimate.
  std::vector<VoxelIterator> previous_roots(
      config_setting_.max_iterations_ > 1 ? pv_list_.size() : 0,
      voxel_map_.cend());
  auto* const root_cache =
      previous_roots.empty() ? nullptr : previous_roots.data();

  int rematch_num = 0;
  Eigen::Matrix<double, (kStateDimension), (kStateDimension)> G, H_T_H, I_STATE;
  G.setZero();
  H_T_H.setZero();
  I_STATE.setIdentity();

  bool flg_EKF_inited, flg_EKF_converged, EKF_stop_flg = 0;
  if (timing) timing->setup_seconds = timer.Toc() / 1000.0;
  for (int iterCount = 0; iterCount < config_setting_.max_iterations_;
       iterCount++) {
    if (timing) {
      ++timing->iterations;
      timer.Tic();
    }
    pcl::PointCloud<pcl::PointXYZI>::Ptr world_lidar(
        new pcl::PointCloud<pcl::PointXYZI>);
    TransformLidar(state_.rot_end, state_.pos_end, feats_down_body_,
                   world_lidar);
    Matrix3d t_var = state_.cov.block<3, 3>(3, 3);
    for (std::size_t i = 0; i < feats_down_body_->size(); i++) {
      PointWithCovariance &pv = pv_list_[i];
      pv.point_b << feats_down_body_->points[i].x,
          feats_down_body_->points[i].y, feats_down_body_->points[i].z;
      pv.point_w << world_lidar->points[i].x, world_lidar->points[i].y,
          world_lidar->points[i].z;

      Matrix3d cov = body_cov_list_[i];
      cov = state_.rot_end * cov * state_.rot_end.transpose() +
            rotation_covariances[i] + t_var;
      pv.var = cov;
      pv.body_var = body_cov_list_[i];
    }
    ptpl_list_.clear();

    if (timing) {
      timing->residual_preparation_seconds += timer.Toc() / 1000.0;
      timer.Tic();
    }
    MatchResiduals(pv_list_, residual_buffers_, root_cache);
    matched_indices_.clear();
    const auto& match_flags = residual_buffers_.match_flags;
    for (std::size_t i = 0; i < match_flags.size(); ++i) {
      if (match_flags[i]) matched_indices_.push_back(i);
    }
    if (timing) {
      timing->residual_search_seconds += timer.Toc() / 1000.0;
      timer.Tic();
    }

    effct_feat_num_ = static_cast<int>(matched_indices_.size());

    // Build the measurement Jacobian and inverse variance in input order.
    Eigen::MatrixXd Hsub(effct_feat_num_, 6);
    Eigen::MatrixXd Hsub_T_R_inv(6, effct_feat_num_);
    Eigen::VectorXd R_inv(effct_feat_num_);
    Eigen::VectorXd meas_vec(effct_feat_num_);
    meas_vec.setZero();
    // The propagated state may alias state_, so cache only for this iteration.
    const Matrix3d propagated_lidar_rotation = state_propagat.rot_end * extR_;
    for (int i = 0; i < effct_feat_num_; i++) {
      const auto& match = residual_buffers_.candidates[matched_indices_[i]];
      Vector3d point_this(match.point_b_);
      point_this = extR_ * point_this + extT_;
      Matrix3d point_crossmat;
      point_crossmat << 0.0, -point_this[2], point_this[1], point_this[2], 0.0,
          -point_this[0], -point_this[1], point_this[0], 0.0;

      Vector3d point_world =
          state_propagat.rot_end * point_this + state_propagat.pos_end;
      Eigen::Matrix<double, 1, 6> J_nq;
      J_nq.block<1, 3>(0, 0) = point_world - match.center_;
      J_nq.block<1, 3>(0, 3) = -match.normal_;

      // Use the existing Eigen assignment path for the point covariance.
      Matrix3d var;
      var = propagated_lidar_rotation * match.body_cov_ *
            propagated_lidar_rotation.transpose();
      double sigma_l = J_nq * match.plane_var_ * J_nq.transpose();
      R_inv(i) = 1.0 / (0.001 + sigma_l +
                        match.normal_.transpose() * var * match.normal_);

      Vector3d A(point_crossmat * state_.rot_end.transpose() * match.normal_);
      Hsub.row(i) << A[0], A[1], A[2], match.normal_[0], match.normal_[1],
          match.normal_[2];
      Hsub_T_R_inv.col(i) << A[0] * R_inv(i), A[1] * R_inv(i), A[2] * R_inv(i),
          match.normal_[0] * R_inv(i), match.normal_[1] * R_inv(i),
          match.normal_[2] * R_inv(i);
      meas_vec(i) = -match.dis_to_plane_;
    }
    if (timing) {
      timing->jacobian_seconds += timer.Toc() / 1000.0;
      timer.Tic();
    }
    EKF_stop_flg = false;
    flg_EKF_converged = false;
    /*** Iterative Kalman Filter Update ***/
    Eigen::MatrixXd K(kStateDimension, effct_feat_num_);
    // auto &&Hsub_T = Hsub.transpose();
    auto &&HTz = Hsub_T_R_inv * meas_vec;
    // fout_dbg<<"HTz: "<<HTz<<endl;
    H_T_H.block<6, 6>(0, 0) = Hsub_T_R_inv * Hsub;
    // EigenSolver<Matrix<double, 6, 6>> es(H_T_H.block<6,6>(0,0));
    Eigen::Matrix<double, (kStateDimension), (kStateDimension)> &&K_1 =
        (H_T_H.block<kStateDimension, kStateDimension>(0, 0) +
         state_.cov.block<kStateDimension, kStateDimension>(0, 0).inverse())
            .inverse();
    G.block<kStateDimension, 6>(0, 0) =
        K_1.block<kStateDimension, 6>(0, 0) * H_T_H.block<6, 6>(0, 0);
    auto vec = state_propagat - state_;
    Eigen::Matrix<double, (kStateDimension), 1> solution =
        K_1.block<kStateDimension, 6>(0, 0) * HTz +
        vec.block<kStateDimension, 1>(0, 0) -
        G.block<kStateDimension, 6>(0, 0) * vec.block<6, 1>(0, 0);
    int minRow, minCol;
    state_ += solution;
    auto rot_add = solution.block<3, 1>(0, 0);
    auto t_add = solution.block<3, 1>(3, 0);
    if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) {
      flg_EKF_converged = true;
    }

    /*** Rematch Judgement ***/

    if (flg_EKF_converged ||
        ((rematch_num == 0) &&
         (iterCount == (config_setting_.max_iterations_ - 2)))) {
      rematch_num++;
    }

    /*** Convergence Judgements and Covariance Update ***/
    if (!EKF_stop_flg && (rematch_num >= 2 ||
                          (iterCount == config_setting_.max_iterations_ - 1))) {
      /*** Covariance Update ***/
      // _state.cov = (I_STATE - G) * _state.cov;
      state_.cov.block<kStateDimension, kStateDimension>(0, 0) =
          (I_STATE.block<kStateDimension, kStateDimension>(0, 0) -
           G.block<kStateDimension, kStateDimension>(0, 0)) *
          state_.cov.block<kStateDimension, kStateDimension>(0, 0);
      // total_distance += (_state.pos_end - position_last).norm();
      position_last_ = state_.pos_end;

      // Eigen::Matrix<double, (DIM_STATE), 1> K_sum  = K.rowwise().sum();
      // Eigen::Matrix<double, (DIM_STATE), 1> P_diag = _state.cov.diagonal();
      EKF_stop_flg = true;
    }
    if (timing) timing->ekf_update_seconds += timer.Toc() / 1000.0;
    if (EKF_stop_flg) {
      if (timing) timer.Tic();
      for (const std::size_t index : matched_indices_) {
        ptpl_list_.push_back(residual_buffers_.candidates[index]);
      }
      if (timing) timing->residual_search_seconds += timer.Toc() / 1000.0;
      break;
    }
  }

  // scan_count++;
}

void VoxelMapManager::TransformLidar(
    const Eigen::Matrix3d rot, const Eigen::Vector3d t,
    const PointCloud::Ptr &input_cloud,
    pcl::PointCloud<pcl::PointXYZI>::Ptr &trans_cloud) {
  pcl::PointCloud<pcl::PointXYZI>().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (std::size_t i = 0; i < input_cloud->size(); i++) {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR_ * p + extT_) + t);
    pcl::PointXYZI pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void VoxelMapManager::BuildVoxelMap() {
  float voxel_size = config_setting_.max_voxel_size_;
  float max_plane_normal_variance = config_setting_.max_plane_normal_variance;
  int max_layer = config_setting_.max_layer_;
  int max_points_num = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = config_setting_.layer_init_num_;

  std::vector<PointWithCovariance> input_points;

  for (std::size_t i = 0; i < feats_down_world_->size(); i++) {
    PointWithCovariance pv;
    pv.point_w << feats_down_world_->points[i].x,
        feats_down_world_->points[i].y, feats_down_world_->points[i].z;
    Vector3d point_this(feats_down_body_->points[i].x,
                        feats_down_body_->points[i].y,
                        feats_down_body_->points[i].z);
    Matrix3d var;
    ComputeBodyCovariance(point_this, config_setting_.dept_err_,
                          config_setting_.beam_err_, var);
    Matrix3d point_crossmat;
    point_crossmat << 0.0, -point_this[2], point_this[1], point_this[2], 0.0,
        -point_this[0], -point_this[1], point_this[0], 0.0;
    var =
        (state_.rot_end * extR_) * var * (state_.rot_end * extR_).transpose() +
        (-point_crossmat) * state_.cov.block<3, 3>(0, 0) *
            (-point_crossmat).transpose() +
        state_.cov.block<3, 3>(3, 3);
    pv.var = var;
    input_points.push_back(pv);
  }

  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++) {
    const PointWithCovariance p_v = input_points[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++) {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) {
        loc_xyz[j] -= 1.0;
      }
    }
    VOXEL_LOCATION position((std::int64_t)loc_xyz[0], (std::int64_t)loc_xyz[1],
                            (std::int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end()) {
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
    } else {
      VoxelOctreeNode *octo_tree =
          new VoxelOctreeNode(max_layer, 0, layer_init_num[0], max_points_num,
                              max_plane_normal_variance);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->quater_length_ = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      voxel_map_[position]->temp_points_.push_back(p_v);
      voxel_map_[position]->new_points_++;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
    }
  }
  for (auto iter = voxel_map_.begin(); iter != voxel_map_.end(); ++iter) {
    iter->second->InitializeOctree();
  }
}

Eigen::Vector3f VoxelMapManager::RGBFromVoxel(const Vector3d &input_point) {
  std::int64_t loc_xyz[3];
  for (int j = 0; j < 3; j++) {
    loc_xyz[j] = floor(input_point[j] / config_setting_.max_voxel_size_);
  }

  VOXEL_LOCATION position((std::int64_t)loc_xyz[0], (std::int64_t)loc_xyz[1],
                          (std::int64_t)loc_xyz[2]);
  std::int64_t ind = loc_xyz[0] + loc_xyz[1] + loc_xyz[2];
  uint k((ind + 100000) % 3);
  Eigen::Vector3f RGB((k == 0) * 255.0, (k == 1) * 255.0, (k == 2) * 255.0);
  return RGB;
}

void VoxelMapManager::UpdateVoxelMap(
    const std::vector<PointWithCovariance> &input_points) {
  float voxel_size = config_setting_.max_voxel_size_;
  float max_plane_normal_variance = config_setting_.max_plane_normal_variance;
  int max_layer = config_setting_.max_layer_;
  int max_points_num = config_setting_.max_points_num_;
  std::vector<int> layer_init_num = config_setting_.layer_init_num_;
  uint plsize = input_points.size();
  for (uint i = 0; i < plsize; i++) {
    const PointWithCovariance p_v = input_points[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++) {
      loc_xyz[j] = p_v.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) {
        loc_xyz[j] -= 1.0;
      }
    }
    VOXEL_LOCATION position((std::int64_t)loc_xyz[0], (std::int64_t)loc_xyz[1],
                            (std::int64_t)loc_xyz[2]);
    auto iter = voxel_map_.find(position);
    if (iter != voxel_map_.end()) {
      voxel_map_[position]->Update(p_v);
    } else {
      VoxelOctreeNode *octo_tree =
          new VoxelOctreeNode(max_layer, 0, layer_init_num[0], max_points_num,
                              max_plane_normal_variance);
      voxel_map_[position] = octo_tree;
      voxel_map_[position]->layer_init_num_ = layer_init_num;
      voxel_map_[position]->quater_length_ = voxel_size / 4;
      voxel_map_[position]->voxel_center_[0] = (0.5 + position.x) * voxel_size;
      voxel_map_[position]->voxel_center_[1] = (0.5 + position.y) * voxel_size;
      voxel_map_[position]->voxel_center_[2] = (0.5 + position.z) * voxel_size;
      voxel_map_[position]->Update(p_v);
    }
  }
}

namespace {

void SearchResidual(const VoxelOctreeNode& node, int layer,
                    const VoxelMapOptions& options, PointWithCovariance& point,
                    bool& passed_gate, double* best_score,
                    PointPlaneMatch& match) {
  const VoxelPlane& plane = *node.plane_ptr_;
  if (!plane.is_plane_) {
    if (layer >= options.max_layer_) return;
    double tree_score = 0.0;
    double* const score = best_score ? best_score : &tree_score;
    for (const auto* leaf : node.leaves_) {
      if (leaf) {
        SearchResidual(*leaf, layer + 1, options, point, passed_gate, score,
                       match);
      }
    }
    return;
  }

  const Eigen::Vector3d& p_w = point.point_w;
  const float dis_to_plane =
      std::fabs(plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) +
                plane.normal_(2) * p_w(2) + plane.d_);
  const float dis_to_center =
      (plane.center_(0) - p_w(0)) * (plane.center_(0) - p_w(0)) +
      (plane.center_(1) - p_w(1)) * (plane.center_(1) - p_w(1)) +
      (plane.center_(2) - p_w(2)) * (plane.center_(2) - p_w(2));
  const float range = std::sqrt(dis_to_center - dis_to_plane * dis_to_plane);
  if (!(range <= 3.0 * plane.radius_)) return;

  Eigen::Matrix<double, 1, 6> jacobian;
  jacobian.block<1, 3>(0, 0) = p_w - plane.center_;
  jacobian.block<1, 3>(0, 3) = -plane.normal_;
  double sigma_l = jacobian * plane.plane_var_ * jacobian.transpose();
  sigma_l += plane.normal_.transpose() * point.var * plane.normal_;
  const double std_dev = std::sqrt(sigma_l);
  if (!(dis_to_plane < options.sigma_num_ * std_dev)) return;
  passed_gate = true;

  // A lone plane that passes a finite three-sigma gate has a positive score.
  if (best_score || !(options.sigma_num_ <= 3.0) || !std::isfinite(sigma_l)) {
    const double score =
        1.0 / std_dev * std::exp(-0.5 * dis_to_plane * dis_to_plane / sigma_l);
    if (!(score > (best_score ? *best_score : 0.0))) return;
    if (best_score) *best_score = score;
  }
  point.normal = plane.normal_;
  match.body_cov_ = point.body_var;
  match.point_b_ = point.point_b;
  match.point_w_ = point.point_w;
  match.plane_var_ = plane.plane_var_;
  match.normal_ = plane.normal_;
  match.center_ = plane.center_;
  match.d_ = plane.d_;
  match.layer_ = layer;
  match.dis_to_plane_ = plane.normal_(0) * p_w(0) + plane.normal_(1) * p_w(1) +
                       plane.normal_(2) * p_w(2) + plane.d_;
  match.is_valid_ = true;
}

}  // namespace

void VoxelMapManager::BuildResidualListOMP(
    std::vector<PointWithCovariance>& points,
    std::vector<PointPlaneMatch>& residuals) {
  residuals.clear();
  // Direct callers own their scratch even when they share a read-only map.
  ResidualBuffers buffers;
  MatchResiduals(points, buffers, nullptr);
  for (std::size_t i = 0; i < buffers.match_flags.size(); ++i) {
    if (buffers.match_flags[i]) {
      residuals.push_back(buffers.candidates[i]);
    }
  }
}

void VoxelMapManager::MatchResiduals(std::vector<PointWithCovariance>& points,
                                     ResidualBuffers& buffers,
                                     VoxelIterator* previous_roots) {
  const double voxel_size = config_setting_.max_voxel_size_;
  const std::size_t point_count = points.size();
  if (buffers.candidates.size() < point_count) {
    // Discard old scratch values before growing the buffer.
    buffers.candidates.clear();
    buffers.candidates.resize(point_count);
  }
  // Independent bytes permit parallel writes without a shared lock.
  buffers.match_flags.assign(point_count, 0);
  const auto& voxels = voxel_map_;
  const auto voxel_end = voxels.end();
  auto root_voxel = voxel_end;
  // Each worker can reuse its last root lookup for consecutive points.
#ifdef LIVO_ATLAS_HAS_OPENMP
#pragma omp parallel for num_threads(openmp_threads_) if(openmp_threads_ > 1) \
    firstprivate(root_voxel)
#endif
  for (std::size_t i = 0; i < point_count; ++i) {
    PointWithCovariance& pv = points[i];
    float loc_xyz[3];
    for (int j = 0; j < 3; j++) {
      loc_xyz[j] = pv.point_w[j] / voxel_size;
      if (loc_xyz[j] < 0) {
        loc_xyz[j] -= 1.0;
      }
    }
    VOXEL_LOCATION position((std::int64_t)loc_xyz[0], (std::int64_t)loc_xyz[1],
                            (std::int64_t)loc_xyz[2]);
    if (root_voxel == voxel_end || !(root_voxel->first == position)) {
      const auto previous_root =
          previous_roots ? previous_roots[i] : voxel_end;
      if (previous_root != voxel_end && previous_root->first == position) {
        root_voxel = previous_root;
      } else {
        root_voxel = voxels.find(position);
      }
    }
    if (previous_roots) previous_roots[i] = root_voxel;
    if (root_voxel != voxel_end) {
      const VoxelOctreeNode* current_octo = root_voxel->second;
      PointPlaneMatch match;
      bool passed_gate = false;
      SearchResidual(*current_octo, 0, config_setting_, pv, passed_gate,
                     nullptr, match);
      if (!passed_gate) {
        VOXEL_LOCATION near_position = position;
        if (loc_xyz[0] >
            (current_octo->voxel_center_[0] + current_octo->quater_length_)) {
          near_position.x = near_position.x + 1;
        } else if (loc_xyz[0] < (current_octo->voxel_center_[0] -
                                 current_octo->quater_length_)) {
          near_position.x = near_position.x - 1;
        }
        if (loc_xyz[1] >
            (current_octo->voxel_center_[1] + current_octo->quater_length_)) {
          near_position.y = near_position.y + 1;
        } else if (loc_xyz[1] < (current_octo->voxel_center_[1] -
                                 current_octo->quater_length_)) {
          near_position.y = near_position.y - 1;
        }
        if (loc_xyz[2] >
            (current_octo->voxel_center_[2] + current_octo->quater_length_)) {
          near_position.z = near_position.z + 1;
        } else if (loc_xyz[2] < (current_octo->voxel_center_[2] -
                                 current_octo->quater_length_)) {
          near_position.z = near_position.z - 1;
        }
        const auto near_voxel = voxels.find(near_position);
        if (near_voxel != voxel_end) {
          SearchResidual(*near_voxel->second, 0, config_setting_, pv,
                         passed_gate, nullptr, match);
        }
      }
      if (match.is_valid_) {
        buffers.candidates[i] = match;
        buffers.match_flags[i] = 1;
      }
    }
  }
}

void VoxelMapManager::BuildSingleResidual(PointWithCovariance& point,
                                         const VoxelOctreeNode* node, int layer,
                                         bool& passed_gate, double& best_score,
                                         PointPlaneMatch& match) {
  SearchResidual(*node, layer, config_setting_, point, passed_gate, &best_score,
                 match);
}

std::vector<livo_atlas::PlaneVisualization> VoxelMapManager::GetVisualization()
    const {
  std::vector<VoxelPlane> planes;
  for (const auto &entry : voxel_map_) {
    GetUpdatePlane(entry.second, config_setting_.max_layer_, planes);
  }
  std::vector<livo_atlas::PlaneVisualization> result;
  result.reserve(planes.size());
  for (const auto &plane : planes) {
    livo_atlas::PlaneVisualization snapshot;
    snapshot.id = plane.id_;
    snapshot.center = plane.center_;
    snapshot.x_axis = plane.x_normal_;
    snapshot.y_axis = plane.y_normal_;
    snapshot.normal = plane.normal_;
    snapshot.variance_diagonal = plane.plane_var_.block<3, 3>(0, 0).diagonal();
    snapshot.eigenvalues << plane.min_eigen_value_, plane.mid_eigen_value_,
        plane.max_eigen_value_;
    snapshot.valid = plane.is_plane_;
    result.push_back(snapshot);
  }
  return result;
}

void VoxelMapManager::GetUpdatePlane(
    const VoxelOctreeNode *current_octo, int pub_max_voxel_layer,
    std::vector<VoxelPlane> &plane_list) const {
  if (current_octo->layer_ > pub_max_voxel_layer) {
    return;
  }
  if (current_octo->plane_ptr_->is_update_) {
    plane_list.push_back(*current_octo->plane_ptr_);
  }
  if (current_octo->layer_ < current_octo->max_layer_) {
    if (!current_octo->plane_ptr_->is_plane_) {
      for (std::size_t i = 0; i < 8; i++) {
        if (current_octo->leaves_[i] != nullptr) {
          GetUpdatePlane(current_octo->leaves_[i], pub_max_voxel_layer,
                         plane_list);
        }
      }
    }
  }
  return;
}

void VoxelMapManager::SlideMap() {
  if ((position_last_ - last_slide_position).norm() <
      config_setting_.slide_distance_m) {
    return;
  }

  // get global id now
  last_slide_position = position_last_;
  float loc_xyz[3];
  for (int j = 0; j < 3; j++) {
    loc_xyz[j] = position_last_[j] / config_setting_.max_voxel_size_;
    if (loc_xyz[j] < 0) {
      loc_xyz[j] -= 1.0;
    }
  }
  // VOXEL_LOCATION position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1],
  // (int64_t)loc_xyz[2]);//discrete global
  RemoveOutsideBounds(
      (std::int64_t)loc_xyz[0] + config_setting_.half_map_size_voxels,
      (std::int64_t)loc_xyz[0] - config_setting_.half_map_size_voxels,
      (std::int64_t)loc_xyz[1] + config_setting_.half_map_size_voxels,
      (std::int64_t)loc_xyz[1] - config_setting_.half_map_size_voxels,
      (std::int64_t)loc_xyz[2] + config_setting_.half_map_size_voxels,
      (std::int64_t)loc_xyz[2] - config_setting_.half_map_size_voxels);
  return;
}

void VoxelMapManager::RemoveOutsideBounds(const int &x_max, const int &x_min,
                                          const int &y_max, const int &y_min,
                                          const int &z_max, const int &z_min) {
  // double delete_time = 0;
  // double last_delete_time = 0;
  for (auto it = voxel_map_.begin(); it != voxel_map_.end();) {
    const VOXEL_LOCATION &loc = it->first;
    bool should_remove = loc.x > x_max || loc.x < x_min || loc.y > y_max ||
                         loc.y < y_min || loc.z > z_max || loc.z < z_min;
    if (should_remove) {
      delete it->second;
      it = voxel_map_.erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace livo_atlas
