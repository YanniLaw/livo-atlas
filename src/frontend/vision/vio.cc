/*
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "livo_atlas/frontend/vision/vio.h"

#include <sophus/se3.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include "livo_atlas/common/tic_toc.h"
#include "livo_atlas/frontend/vision/image_options.h"
#include "livo_atlas/image/image_ops.h"

namespace livo_atlas {
namespace {

// Validate and return the exact anchor used by bilinear sampling. Keep the
// pixel in double precision: float rounding can cross the image boundary.
std::optional<Eigen::Vector2i> PatchOrigin(const cv::Mat &image,
                                           const Vector2d &pixel, int level,
                                           int half_size,
                                           int gradient_margin = 0) {
  if (image.type() != CV_8UC1 || !pixel.allFinite() || level < 0 ||
      level >= 30 || pixel.x() < 0 || pixel.y() < 0 ||
      pixel.x() >= image.cols || pixel.y() >= image.rows) {
    return std::nullopt;
  }
  const int scale = 1 << level;
  const int column = static_cast<int>(pixel.x() / scale) * scale;
  const int row = static_cast<int>(pixel.y() / scale) * scale;
  const std::int64_t margin =
      (std::int64_t{half_size} + gradient_margin) * scale;
  if (column < margin || row < margin || column + margin >= image.cols ||
      row + margin >= image.rows) {
    return std::nullopt;
  }
  return Eigen::Vector2i(column, row);
}

bool IsInsideImage(const Vector2d &pixel, int width, int height, int border) {
  return pixel.allFinite() && pixel.x() >= border && pixel.y() >= border &&
         pixel.x() < width - border && pixel.y() < height - border;
}

}  // namespace

VIOManager::VIOManager(int openmp_threads, double lidar_voxel_size)
    : visual_submap(nullptr),
      openmp_threads_(openmp_threads),
      lidar_voxel_size_(lidar_voxel_size) {
  if (openmp_threads_ <= 0) {
    throw std::invalid_argument("frontend.openmp_threads must be positive");
  }
  if (!std::isfinite(lidar_voxel_size_) || lidar_voxel_size_ <= 0) {
    throw std::invalid_argument("LiDAR voxel size must be finite and positive");
  }
}

VIOManager::~VIOManager() {
  delete visual_submap;
  warp_map.clear();
  for (auto &entry : feat_map) delete entry.second;
  feat_map.clear();
}

void VIOManager::SetImuFromLidarExtrinsic(
    const Vector3d &imu_from_lidar_translation,
    const Matrix3d &imu_from_lidar_rotation) {
  lidar_from_imu_translation_ =
      -imu_from_lidar_rotation.transpose() * imu_from_lidar_translation;
  lidar_from_imu_rotation_ = imu_from_lidar_rotation.transpose();
}

void VIOManager::SetLidarToCameraExtrinsic(
    const livo_atlas::RigidTransform &transform) {
  Rcl = transform.rotation;
  Pcl = transform.translation;
}

void VIOManager::InitializeVio() {
  if (patch_size <= 0 || patch_size % 2 != 0) {
    throw std::invalid_argument(
        "VIO patch_size must be a positive even number");
  }
  visual_submap = new SubSparseMap;

  fx = cam->fx();
  fy = cam->fy();
  cx = cam->cx();
  cy = cam->cy();
  image_resize_factor = cam->scale();

  width = cam->width();
  height = cam->height();

  Rci = Rcl * lidar_from_imu_rotation_;
  Pci = Rcl * lidar_from_imu_translation_ + Pcl;

  Vector3d Pic;
  Matrix3d tmp;
  Jdphi_dR = Rci;
  Pic = -Rci.transpose() * Pci;
  tmp << 0.0, -Pic[2], Pic[1], Pic[2], 0.0, -Pic[0], -Pic[1], Pic[0], 0.0;
  Jdp_dR = -Rci * tmp;

  const auto grid = ComputeImageGrid(width, height, grid_size, grid_n_height);
  grid_size = grid.cell_size;
  grid_n_width = grid.columns;
  grid_n_height = grid.rows;
  length = grid_n_width * grid_n_height;

  if (raycast_en) {
    // cv::Mat img_test = cv::Mat::zeros(height, width, CV_8UC1);
    // uchar* it = (uchar*)img_test.data;

    border_flag.resize(length, 0);

    std::vector<std::vector<Vector3d>>().swap(rays_with_sample_points);
    rays_with_sample_points.reserve(length);

    float d_min = 0.1;
    float d_max = 3.0;
    float step = 0.2;
    for (int grid_row = 1; grid_row <= grid_n_height; grid_row++) {
      for (int grid_col = 1; grid_col <= grid_n_width; grid_col++) {
        std::vector<Vector3d> SamplePointsEachGrid;
        int index = (grid_row - 1) * grid_n_width + grid_col - 1;

        if (grid_row == 1 || grid_col == 1 || grid_row == grid_n_height ||
            grid_col == grid_n_width)
          border_flag[index] = 1;

        int u = std::min(width - 1, grid_size / 2 + (grid_col - 1) * grid_size);
        int v =
            std::min(height - 1, grid_size / 2 + (grid_row - 1) * grid_size);
        // it[ u + v * width ] = 255;
        for (float d_temp = d_min; d_temp <= d_max; d_temp += step) {
          Vector3d xyz;
          xyz = cam->Unproject(u, v);
          xyz *= d_temp / xyz[2];
          // xyz[0] = (u - cx) / fx * d_temp;
          // xyz[1] = (v - cy) / fy * d_temp;
          // xyz[2] = d_temp;
          SamplePointsEachGrid.push_back(xyz);
        }
        rays_with_sample_points.push_back(SamplePointsEachGrid);
      }
    }
    // rays_with_sample_points[0].capacity(): %d, rays_with_sample_points[0]:
    // %d\n", rays_with_sample_points.size(),
    // rays_with_sample_points.capacity(),
    // rays_with_sample_points[0].capacity(),
    // rays_with_sample_points[0].size()); for cv::imshow("img_test", img_test);
    // cv::waitKey(1);
  }

  cell_types_.resize(length);
  map_index.resize(length);
  map_dist.resize(length);
  update_flag.resize(length);
  scan_value.resize(length);

  patch_size_total = patch_size * patch_size;
  patch_size_half = static_cast<int>(patch_size / 2);
  patch_buffer.resize(patch_size_total);
  warp_len = patch_size_total * patch_pyramid_level;
  border = (patch_size_half + 1) * (1 << patch_pyramid_level);

  retrieve_voxel_points.reserve(length);
  append_voxel_points.reserve(length);

  sub_feat_map.clear();
}

void VIOManager::ResetGrid() {
  std::fill(cell_types_.begin(), cell_types_.end(), TYPE_UNKNOWN);
  std::fill(map_index.begin(), map_index.end(), 0);
  std::fill(map_dist.begin(), map_dist.end(), 10000.0f);
  std::fill(update_flag.begin(), update_flag.end(), 0);
  std::fill(scan_value.begin(), scan_value.end(), 0.0f);

  retrieve_voxel_points.clear();
  retrieve_voxel_points.resize(length);

  append_voxel_points.clear();
  append_voxel_points.resize(length);

  total_points = 0;
}

// void VIOManager::resetRvizDisplay()
// {
// sub_map_ray.clear();
// sub_map_ray_fov.clear();
// visual_sub_map_cur.clear();
// visual_converged_point.clear();
// map_cur_frame.clear();
// sample_points.clear();
// }

void VIOManager::ComputeProjectionJacobian(Vector3d p,
                                           Eigen::Matrix<double, (2), (3)> &J) {
  const double x = p[0];
  const double y = p[1];
  const double z_inv = 1. / p[2];
  const double z_inv_2 = z_inv * z_inv;
  J(0, 0) = fx * z_inv;
  J(0, 1) = 0.0;
  J(0, 2) = -fx * x * z_inv_2;
  J(1, 0) = 0.0;
  J(1, 1) = fy * z_inv;
  J(1, 2) = -fy * y * z_inv_2;
}

bool VIOManager::GetImagePatch(const cv::Mat &img, const Vector2d &pc,
                               float *patch_tmp, int level) {
  const auto origin = PatchOrigin(img, pc, level, patch_size_half);
  if (!origin) return false;
  const auto stride = static_cast<std::ptrdiff_t>(img.step[0]);
  const double u_ref = pc[0];
  const double v_ref = pc[1];
  const int scale = (1 << level);
  const int u_ref_i = origin->x();
  const int v_ref_i = origin->y();
  const float subpix_u_ref = (u_ref - u_ref_i) / scale;
  const float subpix_v_ref = (v_ref - v_ref_i) / scale;
  const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
  const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
  const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
  const float w_ref_br = subpix_u_ref * subpix_v_ref;
  for (int x = 0; x < patch_size; x++) {
    std::uint8_t *img_ptr =
        (std::uint8_t *)img.data +
        (v_ref_i - patch_size_half * scale + x * scale) * stride +
        (u_ref_i - patch_size_half * scale);
    for (int y = 0; y < patch_size; y++, img_ptr += scale) {
      patch_tmp[patch_size_total * level + x * patch_size + y] =
          w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] +
          w_ref_bl * img_ptr[scale * stride] +
          w_ref_br * img_ptr[scale * stride + scale];
    }
  }
  return true;
}

void VIOManager::InsertPointIntoVoxelMap(VisualPoint *pt_new) {
  Vector3d pt_w(pt_new->pos_[0], pt_new->pos_[1], pt_new->pos_[2]);
  double voxel_size = 0.5;
  const auto position = VoxelKey(pt_w, voxel_size);
  auto iter = feat_map.find(position);
  if (iter != feat_map.end()) {
    iter->second->voxel_points.push_back(pt_new);
    iter->second->count++;
  } else {
    VisualVoxel *ot = new VisualVoxel(0);
    ot->voxel_points.push_back(pt_new);
    feat_map[position] = ot;
  }
}

void VIOManager::GetHomographyWarpMatrix(const livo_atlas::Camera &cam,
                                         const Vector2d &px_ref,
                                         const Vector3d &xyz_ref,
                                         const Vector3d &normal_ref,
                                         const Sophus::SE3 &T_cur_ref,
                                         const int level_ref,
                                         Eigen::Matrix2d &A_cur_ref) {
  // create homography matrix
  const Vector3d t = T_cur_ref.inverse().translation();
  const Eigen::Matrix3d H_cur_ref =
      T_cur_ref.rotation_matrix() *
      (normal_ref.dot(xyz_ref) * Eigen::Matrix3d::Identity() -
       t * normal_ref.transpose());
  // Compute affine warp matrix A_ref_cur using homography projection
  const int kHalfPatchSize = 4;
  Vector3d f_du_ref(cam.Unproject(px_ref + Eigen::Vector2d(kHalfPatchSize, 0) *
                                               (1 << level_ref)));
  Vector3d f_dv_ref(cam.Unproject(px_ref + Eigen::Vector2d(0, kHalfPatchSize) *
                                               (1 << level_ref)));
  //   f_du_ref = f_du_ref/f_du_ref[2];
  //   f_dv_ref = f_dv_ref/f_dv_ref[2];
  const Vector3d f_cur(H_cur_ref * xyz_ref);
  const Vector3d f_du_cur = H_cur_ref * f_du_ref;
  const Vector3d f_dv_cur = H_cur_ref * f_dv_ref;
  Vector2d px_cur(cam.Project(f_cur));
  Vector2d px_du_cur(cam.Project(f_du_cur));
  Vector2d px_dv_cur(cam.Project(f_dv_cur));
  A_cur_ref.col(0) = (px_du_cur - px_cur) / kHalfPatchSize;
  A_cur_ref.col(1) = (px_dv_cur - px_cur) / kHalfPatchSize;
}

void VIOManager::GetAffineWarpMatrix(
    const livo_atlas::Camera &cam, const Vector2d &px_ref,
    const Vector3d &f_ref, const double depth_ref, const Sophus::SE3 &T_cur_ref,
    const int level_ref, const int pyramid_level, const int halfpatch_size,
    Eigen::Matrix2d &A_cur_ref) {
  // Compute affine warp matrix A_ref_cur
  const Vector3d xyz_ref(f_ref * depth_ref);
  Vector3d xyz_du_ref(
      cam.Unproject(px_ref + Vector2d(halfpatch_size, 0) * (1 << level_ref) *
                                 (1 << pyramid_level)));
  Vector3d xyz_dv_ref(
      cam.Unproject(px_ref + Vector2d(0, halfpatch_size) * (1 << level_ref) *
                                 (1 << pyramid_level)));
  xyz_du_ref *= xyz_ref[2] / xyz_du_ref[2];
  xyz_dv_ref *= xyz_ref[2] / xyz_dv_ref[2];
  const Vector2d px_cur(cam.Project(T_cur_ref * (xyz_ref)));
  const Vector2d px_du(cam.Project(T_cur_ref * (xyz_du_ref)));
  const Vector2d px_dv(cam.Project(T_cur_ref * (xyz_dv_ref)));
  A_cur_ref.col(0) = (px_du - px_cur) / halfpatch_size;
  A_cur_ref.col(1) = (px_dv - px_cur) / halfpatch_size;
}

void VIOManager::WarpPatch(const Eigen::Matrix2d &A_cur_ref,
                           const cv::Mat &img_ref, const Vector2d &px_ref,
                           const int level_ref, const int search_level,
                           const int pyramid_level, const int halfpatch_size,
                           float *patch) {
  const int patch_size = halfpatch_size * 2;
  const Eigen::Matrix2f A_ref_cur = A_cur_ref.inverse().cast<float>();
  if (std::isnan(A_ref_cur(0, 0))) {
    return;
  }

  const float right = static_cast<float>(img_ref.cols - 1);
  const float bottom = static_cast<float>(img_ref.rows - 1);
  // Exact bounds let the clipping test qualify a finite pixel for sampling.
  const bool sample_directly =
      !img_ref.empty() && img_ref.type() == CV_8UC1 &&
      static_cast<double>(right) == img_ref.cols - 1 &&
      static_cast<double>(bottom) == img_ref.rows - 1;
  const auto stride = img_ref.step[0];
  for (int y = 0; y < patch_size; ++y) {
    for (int x = 0; x < patch_size; ++x) {
      Vector2f px_patch(x - halfpatch_size, y - halfpatch_size);
      px_patch *= (1 << search_level);
      px_patch *= (1 << pyramid_level);
      const Vector2f px(A_ref_cur * px_patch + px_ref.cast<float>());
      float value;
      if (px[0] < 0 || px[1] < 0 || px[0] >= right || px[1] >= bottom) {
        value = 0;
      } else if (sample_directly && std::isfinite(px[0]) &&
                 std::isfinite(px[1])) {
        const int col = static_cast<int>(px[0]);
        const int row = static_cast<int>(px[1]);
        const auto* pixel = img_ref.ptr<unsigned char>(row) + col;
        value = image_internal::BilinearGray8(pixel, stride, px[0] - col,
                                             px[1] - row);
      } else {
        value = InterpolateGray8(img_ref, px[0], px[1]);
      }
      patch[patch_size_total * pyramid_level + y * patch_size + x] = value;
    }
  }
}

int VIOManager::SelectSearchLevel(const Eigen::Matrix2d &A_cur_ref,
                                  const int max_level) {
  // Compute patch level in other image
  int search_level = 0;
  double D = A_cur_ref.determinant();
  while (D > 3.0 && search_level < max_level) {
    search_level += 1;
    D *= 0.25;
  }
  return search_level;
}

double VIOManager::ComputeNcc(float *ref_patch, float *cur_patch,
                              int patch_size) {
  double sum_ref = std::accumulate(ref_patch, ref_patch + patch_size, 0.0);
  double mean_ref = sum_ref / patch_size;

  double sum_cur = std::accumulate(cur_patch, cur_patch + patch_size, 0.0);
  double mean_curr = sum_cur / patch_size;

  double numerator = 0, demoniator1 = 0, demoniator2 = 0;
  for (int i = 0; i < patch_size; i++) {
    double n = (ref_patch[i] - mean_ref) * (cur_patch[i] - mean_curr);
    numerator += n;
    demoniator1 += (ref_patch[i] - mean_ref) * (ref_patch[i] - mean_ref);
    demoniator2 += (cur_patch[i] - mean_curr) * (cur_patch[i] - mean_curr);
  }
  return numerator / std::sqrt(demoniator1 * demoniator2 + 1e-10);
}

void VIOManager::RetrieveFromVisualSparseMap(
    cv::Mat img, std::vector<PointWithCovariance> &pg,
    const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode *> &plane_map) {
  if (feat_map.size() <= 0) return;

  // pg_down->reserve(feat_map.size());
  // downSizeFilter.setInputCloud(pg);
  // downSizeFilter.filter(*pg_down);

  // resetRvizDisplay();
  visual_submap->reset();

  // Controls whether to include the visual submap from the previous frame.
  sub_feat_map.clear();

  float voxel_size = 0.5;

  if (!normal_en) warp_map.clear();

  cv::Mat depth_img = cv::Mat::zeros(height, width, CV_32FC1);
  float *it = (float *)depth_img.data;

  // float it[height * width] = {0.0};

  // double t_insert, t_depth, t_position;
  // t_insert=t_depth=t_position=0;

  for (int i = 0; i < pg.size(); i++) {
    Vector3d pt_w = pg[i].point_w;

    const auto position = VoxelKey(pt_w, voxel_size);

    sub_feat_map[position] = 0;

    Vector3d pt_c(new_frame_->WorldToCamera(pt_w));

    if (pt_c.allFinite() && pt_c.z() > 0) {
      Vector2d px;
      // px[0] = fx * pt_c[0]/pt_c[2] + cx;
      // px[1] = fy * pt_c[1]/pt_c[2]+ cy;
      px = new_frame_->cam_->Project(pt_c);

      if (IsInsideImage(px, width, height, border)) {
        // cv::circle(img_cp, cv::Point2f(px[0], px[1]), 3, cv::Scalar(0, 0,
        // 255), -1, 8);
        float depth = pt_c[2];
        int col = int(px[0]);
        int row = int(px[1]);
        it[width * row + col] = depth;
      }
    }
  }

  // imshow("depth_img", depth_img);

  std::vector<VOXEL_LOCATION> DeleteKeyList;

  for (auto &iter : sub_feat_map) {
    VOXEL_LOCATION position = iter.first;

    auto corre_voxel = feat_map.find(position);

    if (corre_voxel != feat_map.end()) {
      bool voxel_in_fov = false;
      std::vector<VisualPoint *> &voxel_points =
          corre_voxel->second->voxel_points;
      int voxel_num = voxel_points.size();

      for (int i = 0; i < voxel_num; i++) {
        VisualPoint *pt = voxel_points[i];
        if (pt == nullptr) continue;
        if (pt->obs_.size() == 0) continue;

        Vector3d norm_vec(new_frame_->T_f_w_.rotation_matrix() * pt->normal_);
        Vector3d dir(new_frame_->T_f_w_ * pt->pos_);
        if (!dir.allFinite() || dir.z() <= 0) continue;
        // dir.normalize();
        // if (dir.dot(norm_vec) <= 0.17) continue; // 0.34 70 degree  0.17 80
        // degree 0.08 85 degree

        Vector2d pc(new_frame_->WorldToPixel(pt->pos_));
        if (IsInsideImage(pc, width, height, border)) {
          // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(0, 255,
          // 255), -1, 8);
          voxel_in_fov = true;
          int index = static_cast<int>(pc[1] / grid_size) * grid_n_width +
                      static_cast<int>(pc[0] / grid_size);
          cell_types_[index] = TYPE_MAP;
          Vector3d obs_vec(new_frame_->CameraPositionInWorld() - pt->pos_);
          float cur_dist = obs_vec.norm();
          if (cur_dist <= map_dist[index]) {
            map_dist[index] = cur_dist;
            retrieve_voxel_points[index] = pt;
          }
        }
      }
      if (!voxel_in_fov) {
        DeleteKeyList.push_back(position);
      }
    }
  }

  // RayCasting Module
  if (raycast_en) {
    for (int i = 0; i < length; i++) {
      if (cell_types_[i] == TYPE_MAP || border_flag[i] == 1) continue;

      // int row = static_cast<int>(i / grid_n_width) * grid_size + grid_size /
      // 2; int col = (i - static_cast<int>(i / grid_n_width) * grid_n_width) *
      // grid_size + grid_size / 2;

      // cv::circle(img_cp, cv::Point2f(col, row), 3, cv::Scalar(255, 255, 0),
      // -1, 8);

      // vector<V3D> sample_points_temp;
      // bool add_sample = false;

      for (const auto &it : rays_with_sample_points[i]) {
        Vector3d sample_point_w = new_frame_->CameraToWorld(it);
        // sample_points_temp.push_back(sample_point_w);

        const auto sample_pos = VoxelKey(sample_point_w, voxel_size);

        auto corre_sub_feat_map = sub_feat_map.find(sample_pos);
        if (corre_sub_feat_map != sub_feat_map.end()) break;

        auto corre_feat_map = feat_map.find(sample_pos);
        if (corre_feat_map != feat_map.end()) {
          bool voxel_in_fov = false;

          std::vector<VisualPoint *> &voxel_points =
              corre_feat_map->second->voxel_points;
          int voxel_num = voxel_points.size();
          if (voxel_num == 0) continue;

          for (int j = 0; j < voxel_num; j++) {
            VisualPoint *pt = voxel_points[j];

            if (pt == nullptr) continue;
            if (pt->obs_.size() == 0) continue;

            // sub_map_ray.push_back(pt); // cloud_visual_sub_map
            // add_sample = true;

            Vector3d norm_vec(new_frame_->T_f_w_.rotation_matrix() *
                              pt->normal_);
            Vector3d dir(new_frame_->T_f_w_ * pt->pos_);
            if (!dir.allFinite() || dir.z() <= 0) continue;
            dir.normalize();
            // if (dir.dot(norm_vec) <= 0.17) continue; // 0.34 70 degree 0.17
            // 80 degree 0.08 85 degree

            Vector2d pc(new_frame_->WorldToPixel(pt->pos_));

            if (IsInsideImage(pc, width, height, border)) {
              // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3,
              // cv::Scalar(255, 255, 0), -1, 8); sub_map_ray_fov.push_back(pt);

              voxel_in_fov = true;
              int index = static_cast<int>(pc[1] / grid_size) * grid_n_width +
                          static_cast<int>(pc[0] / grid_size);
              cell_types_[index] = TYPE_MAP;
              Vector3d obs_vec(new_frame_->CameraPositionInWorld() - pt->pos_);

              float cur_dist = obs_vec.norm();

              if (cur_dist <= map_dist[index]) {
                map_dist[index] = cur_dist;
                retrieve_voxel_points[index] = pt;
              }
            }
          }

          if (voxel_in_fov) sub_feat_map[sample_pos] = 0;
          break;
        } else {
          const auto lidar_position =
              VoxelKey(sample_point_w, lidar_voxel_size_);
          auto iter = plane_map.find(lidar_position);
          if (iter != plane_map.end()) {
            VoxelOctreeNode *current_octo;
            current_octo = iter->second->FindCorrespondence(sample_point_w);
            if (current_octo->plane_ptr_->is_plane_) {
              PointWithCovariance plane_center;
              VoxelPlane &plane = *current_octo->plane_ptr_;
              plane_center.point_w = plane.center_;
              plane_center.normal = plane.normal_;
              visual_submap->add_from_voxel_map.push_back(plane_center);
              break;
            }
          }
        }
      }
      // if(add_sample) sample_points.push_back(sample_points_temp);
    }
  }

  for (auto &key : DeleteKeyList) {
    sub_feat_map.erase(key);
  }

  // double t_2, t_3, t_4, t_5;
  // t_2=t_3=t_4=t_5=0;

  for (int i = 0; i < length; i++) {
    if (cell_types_[i] == TYPE_MAP) {
      VisualPoint *pt = retrieve_voxel_points[i];
      // visual_sub_map_cur.push_back(pt); // before

      Vector2d pc(new_frame_->WorldToPixel(pt->pos_));

      // cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 3, cv::Scalar(0, 0, 255),
      // -1, 8); // Green Sparse Align tracked

      Vector3d pt_cam(new_frame_->WorldToCamera(pt->pos_));
      bool depth_continous = false;
      for (int u = -patch_size_half; u <= patch_size_half; u++) {
        for (int v = -patch_size_half; v <= patch_size_half; v++) {
          if (u == 0 && v == 0) continue;

          float depth = it[width * (v + int(pc[1])) + u + int(pc[0])];

          if (depth == 0.) continue;

          double delta_dist = std::abs(pt_cam[2] - depth);

          if (delta_dist > 0.5) {
            depth_continous = true;
            break;
          }
        }
        if (depth_continous) break;
      }
      if (depth_continous) continue;

      Feature *ref_ftr = nullptr;
      std::vector<float> patch_wrap(warp_len);

      int search_level;
      Eigen::Matrix2d A_cur_ref_zero;

      if (!pt->is_normal_initialized_) continue;

      if (normal_en) {
        float phtometric_errors_min = std::numeric_limits<float>::max();

        if (pt->obs_.size() == 1) {
          ref_ftr = *pt->obs_.begin();
          pt->ref_patch = ref_ftr;
          pt->has_ref_patch_ = true;
        } else if (!pt->has_ref_patch_) {
          for (auto it = pt->obs_.begin(), ite = pt->obs_.end(); it != ite;
               ++it) {
            Feature *ref_patch_temp = *it;
            float *patch_temp = ref_patch_temp->patch_;
            float phtometric_errors = 0.0;
            int count = 0;
            for (auto itm = pt->obs_.begin(), itme = pt->obs_.end();
                 itm != itme; ++itm) {
              if ((*itm)->frame_id == ref_patch_temp->frame_id) continue;
              float *patch_cache = (*itm)->patch_;

              for (int ind = 0; ind < patch_size_total; ind++) {
                phtometric_errors += (patch_temp[ind] - patch_cache[ind]) *
                                     (patch_temp[ind] - patch_cache[ind]);
              }
              count++;
            }
            phtometric_errors = phtometric_errors / count;
            if (phtometric_errors < phtometric_errors_min) {
              phtometric_errors_min = phtometric_errors;
              ref_ftr = ref_patch_temp;
            }
          }
          pt->ref_patch = ref_ftr;
          pt->has_ref_patch_ = true;
        } else {
          ref_ftr = pt->ref_patch;
        }
      } else {
        if (!pt->FindCloseViewObservation(new_frame_->CameraPositionInWorld(),
                                          ref_ftr, pc))
          continue;
      }

      if (ref_ftr == nullptr) continue;
      pt->ref_patch = ref_ftr;
      pt->has_ref_patch_ = true;

      if (normal_en) {
        Vector3d norm_vec =
            (ref_ftr->T_f_w_.rotation_matrix() * pt->normal_).normalized();

        Vector3d pf(ref_ftr->T_f_w_ * pt->pos_);
        // V3D pf_norm = pf.normalized();

        // double cos_theta = norm_vec.dot(pf_norm);
        // if(cos_theta < 0) norm_vec = -norm_vec;
        // if (abs(cos_theta) < 0.08) continue; // 0.5 60 degree 0.34 70 degree
        // 0.17 80 degree 0.08 85 degree

        Sophus::SE3 T_cur_ref = new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse();

        GetHomographyWarpMatrix(*cam, ref_ftr->px_, pf, norm_vec, T_cur_ref, 0,
                                A_cur_ref_zero);

        search_level = SelectSearchLevel(A_cur_ref_zero, 2);
      } else {
        auto iter_warp = warp_map.find(ref_ftr->frame_id);
        if (iter_warp != warp_map.end()) {
          search_level = iter_warp->second.search_level;
          A_cur_ref_zero = iter_warp->second.A_cur_ref;
        } else {
          GetAffineWarpMatrix(
              *cam, ref_ftr->px_, ref_ftr->f_,
              (ref_ftr->CameraPositionInWorld() - pt->pos_).norm(),
              new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse(), ref_ftr->level_,
              0, patch_size_half, A_cur_ref_zero);

          search_level = SelectSearchLevel(A_cur_ref_zero, 2);

          warp_map.emplace(ref_ftr->frame_id,
                           PatchWarp(search_level, A_cur_ref_zero));
        }
      }

      for (int pyramid_level = 0; pyramid_level <= patch_pyramid_level - 1;
           pyramid_level++) {
        WarpPatch(A_cur_ref_zero, ref_ftr->img_, ref_ftr->px_, ref_ftr->level_,
                  search_level, pyramid_level, patch_size_half,
                  patch_wrap.data());
      }

      if (!GetImagePatch(img, pc, patch_buffer.data(), 0)) continue;

      float error = 0.0;
      for (int ind = 0; ind < patch_size_total; ind++) {
        error += (ref_ftr->inv_expo_time_ * patch_wrap[ind] -
                  state->inv_expo_time * patch_buffer[ind]) *
                 (ref_ftr->inv_expo_time_ * patch_wrap[ind] -
                  state->inv_expo_time * patch_buffer[ind]);
      }

      if (ncc_en) {
        double ncc = ComputeNcc(patch_wrap.data(), patch_buffer.data(),
                                patch_size_total);
        if (ncc < ncc_thre) {
          // cell_types_[i] = TYPE_UNKNOWN;
          continue;
        }
      }

      if (error > outlier_threshold * patch_size_total) continue;

      visual_submap->voxel_points.push_back(pt);
      visual_submap->propa_errors.push_back(error);
      visual_submap->search_levels.push_back(search_level);
      visual_submap->errors.push_back(error);
      // The submap takes ownership of this completed patch.
      visual_submap->warp_patch.push_back(std::move(patch_wrap));
      visual_submap->inv_expo_list.push_back(ref_ftr->inv_expo_time_);
    }
  }
  total_points = visual_submap->voxel_points.size();

  // "<<t_5<<endl;
}

void VIOManager::ComputeJacobianAndUpdateEkf(cv::Mat img) {
  if (total_points == 0) return;

  G.setZero();

  for (int level = patch_pyramid_level - 1; level >= 0; level--) {
    if (inverse_composition_en) {
      has_ref_patch_cache = false;
      UpdateStateInverse(img, level);
    } else
      UpdateState(img, level);
  }
  state->cov -= G * state->cov;
  UpdateFrameState(*state);
}

void VIOManager::GenerateVisualMapPoints(cv::Mat img,
                                         std::vector<PointWithCovariance> &pg) {
  if (pg.size() <= 10) return;

  for (int i = 0; i < pg.size(); i++) {
    if (pg[i].normal == Vector3d(0, 0, 0)) continue;

    Vector3d pt = pg[i].point_w;
    const Vector3d camera_point = new_frame_->WorldToCamera(pt);
    if (!camera_point.allFinite() || camera_point.z() <= 0) continue;
    Vector2d pc(new_frame_->cam_->Project(camera_point));
    if (!pc.allFinite()) continue;

    if (IsInsideImage(pc, width, height, border)) {
      int index = static_cast<int>(pc[1] / grid_size) * grid_n_width +
                  static_cast<int>(pc[0] / grid_size);

      if (cell_types_[index] != TYPE_MAP) {
        float cur_value = livo_atlas::ShiTomasiScore(img, pc[0], pc[1]);
        // if (cur_value < 5) continue;
        if (cur_value > scan_value[index]) {
          scan_value[index] = cur_value;
          append_voxel_points[index] = pg[i];
          cell_types_[index] = TYPE_POINTCLOUD;
        }
      }
    }
  }

  for (int j = 0; j < visual_submap->add_from_voxel_map.size(); j++) {
    Vector3d pt = visual_submap->add_from_voxel_map[j].point_w;
    const Vector3d camera_point = new_frame_->WorldToCamera(pt);
    if (!camera_point.allFinite() || camera_point.z() <= 0) continue;
    Vector2d pc(new_frame_->cam_->Project(camera_point));
    if (!pc.allFinite()) continue;

    if (IsInsideImage(pc, width, height, border)) {
      int index = static_cast<int>(pc[1] / grid_size) * grid_n_width +
                  static_cast<int>(pc[0] / grid_size);

      if (cell_types_[index] != TYPE_MAP) {
        float cur_value = livo_atlas::ShiTomasiScore(img, pc[0], pc[1]);
        if (cur_value > scan_value[index]) {
          scan_value[index] = cur_value;
          append_voxel_points[index] = visual_submap->add_from_voxel_map[j];
          cell_types_[index] = TYPE_POINTCLOUD;
        }
      }
    }
  }

  for (int i = 0; i < length; i++) {
    if (cell_types_[i] == TYPE_POINTCLOUD)  // && (scan_value[i]>=50))
    {
      PointWithCovariance pt_var = append_voxel_points[i];
      Vector3d pt = pt_var.point_w;

      Vector3d norm_vec(new_frame_->T_f_w_.rotation_matrix() * pt_var.normal);
      Vector3d dir(new_frame_->T_f_w_ * pt);
      dir.normalize();
      double cos_theta = dir.dot(norm_vec);
      // if(std::fabs(cos_theta)<0.34) continue; // 70 degree
      const Vector3d camera_point = new_frame_->WorldToCamera(pt);
      if (!camera_point.allFinite() || camera_point.z() <= 0) continue;
      Vector2d pc(new_frame_->cam_->Project(camera_point));
      if (!pc.allFinite()) continue;

      auto patch = std::make_unique<float[]>(patch_size_total);
      if (!GetImagePatch(img, pc, patch.get(), 0)) continue;

      VisualPoint *pt_new = new VisualPoint(pt);

      Vector3d f = cam->Unproject(pc);
      Feature *ftr_new =
          new Feature(pt_new, patch.get(), pc, f, new_frame_->T_f_w_, 0);
      patch.release();
      ftr_new->img_ = img;
      ftr_new->frame_id = new_frame_->id_;
      ftr_new->inv_expo_time_ = state->inv_expo_time;

      pt_new->AddFeatureObservation(ftr_new);
      pt_new->covariance_ = pt_var.var;
      pt_new->is_normal_initialized_ = true;

      if (cos_theta < 0) {
        pt_new->normal_ = -pt_var.normal;
      } else {
        pt_new->normal_ = pt_var.normal;
      }

      pt_new->previous_normal_ = pt_new->normal_;

      InsertPointIntoVoxelMap(pt_new);
      // map_cur_frame.push_back(pt_new);
    }
  }
}

void VIOManager::UpdateVisualMapPoints(cv::Mat img) {
  if (total_points == 0) return;

  Sophus::SE3 pose_cur = new_frame_->T_f_w_;
  for (int i = 0; i < total_points; i++) {
    VisualPoint *pt = visual_submap->voxel_points[i];
    if (pt == nullptr) continue;
    if (pt->is_converged_) {
      pt->DeleteNonReferencePatchFeatures();
      continue;
    }

    const Vector3d camera_point = new_frame_->WorldToCamera(pt->pos_);
    if (!camera_point.allFinite() || camera_point.z() <= 0) continue;
    const Vector2d pc = cam->Project(camera_point);
    bool add_flag = false;

    // TODO: condition: distance and view_angle
    // Step 1: time
    Feature *last_feature = pt->obs_.back();
    // if(new_frame_->id_ >= last_feature->frame_id + 10) add_flag = true; // 10

    // Step 2: delta_pose
    Sophus::SE3 pose_ref = last_feature->T_f_w_;
    Sophus::SE3 delta_pose = pose_ref * pose_cur.inverse();
    double delta_p = delta_pose.translation().norm();
    double delta_theta =
        (delta_pose.rotation_matrix().trace() > 3.0 - 1e-6)
            ? 0.0
            : std::acos(0.5 * (delta_pose.rotation_matrix().trace() - 1));
    if (delta_p > 0.5 || delta_theta > 0.3) add_flag = true;  // 0.5 || 0.3

    // Step 3: pixel distance
    Vector2d last_px = last_feature->px_;
    double pixel_dist = (pc - last_px).norm();
    if (pixel_dist > 40) add_flag = true;

    if (add_flag) {
      auto patch_temp = std::make_unique<float[]>(patch_size_total);
      if (!GetImagePatch(img, pc, patch_temp.get(), 0)) continue;
      Vector3d f = cam->Unproject(pc);
      auto ftr_new = std::make_unique<Feature>(pt, patch_temp.get(), pc, f,
                                               new_frame_->T_f_w_,
                                               visual_submap->search_levels[i]);
      patch_temp.release();
      ftr_new->img_ = img;
      ftr_new->frame_id = new_frame_->id_;
      ftr_new->inv_expo_time_ = state->inv_expo_time;
      Feature *replaced = nullptr;
      if (pt->obs_.size() >= 30) {
        pt->FindMinimumScoreFeature(new_frame_->CameraPositionInWorld(),
                                    replaced);
      }
      // Publish a complete observation before removing any existing history.
      pt->AddFeatureObservation(ftr_new.get());
      ftr_new.release();
      if (replaced != nullptr) pt->RemoveFeatureObservation(replaced);
      update_flag[i] = 1;
    }
  }
}

void VIOManager::UpdateReferencePatches(
    const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode *> &plane_map) {
  if (total_points == 0) return;

  for (int i = 0; i < visual_submap->voxel_points.size(); i++) {
    VisualPoint *pt = visual_submap->voxel_points[i];

    if (!pt->is_normal_initialized_) continue;
    if (pt->is_converged_) continue;
    if (pt->obs_.size() <= 5) continue;
    if (update_flag[i] == 0) continue;

    const Vector3d &p_w = pt->pos_;
    const auto position = VoxelKey(p_w, lidar_voxel_size_);
    auto iter = plane_map.find(position);
    if (iter != plane_map.end()) {
      VoxelOctreeNode *current_octo;
      current_octo = iter->second->FindCorrespondence(p_w);
      if (current_octo->plane_ptr_->is_plane_) {
        VoxelPlane &plane = *current_octo->plane_ptr_;
        float dis_to_plane = plane.normal_(0) * p_w(0) +
                             plane.normal_(1) * p_w(1) +
                             plane.normal_(2) * p_w(2) + plane.d_;
        float dis_to_plane_abs = std::fabs(dis_to_plane);
        float dis_to_center =
            (plane.center_(0) - p_w(0)) * (plane.center_(0) - p_w(0)) +
            (plane.center_(1) - p_w(1)) * (plane.center_(1) - p_w(1)) +
            (plane.center_(2) - p_w(2)) * (plane.center_(2) - p_w(2));
        float range_dis =
            std::sqrt(dis_to_center - dis_to_plane * dis_to_plane);
        if (range_dis <= 3 * plane.radius_) {
          Eigen::Matrix<double, 1, 6> J_nq;
          J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
          J_nq.block<1, 3>(0, 3) = -plane.normal_;
          double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
          sigma_l +=
              plane.normal_.transpose() * pt->covariance_ * plane.normal_;

          if (dis_to_plane_abs < 3 * std::sqrt(sigma_l)) {
            // V3D norm_vec(new_frame_->T_f_w_.rotation_matrix() *
            // plane.normal_); V3D pf(new_frame_->T_f_w_ * pt->pos_); V3D
            // pf_ref(pt->ref_patch->T_f_w_ * pt->pos_); V3D
            // norm_vec_ref(pt->ref_patch->T_f_w_.rotation_matrix() *
            // plane.normal); double cos_ref = pf_ref.dot(norm_vec_ref);

            if (pt->previous_normal_.dot(plane.normal_) < 0) {
              pt->normal_ = -plane.normal_;
            } else {
              pt->normal_ = plane.normal_;
            }

            double normal_update = (pt->normal_ - pt->previous_normal_).norm();

            pt->previous_normal_ = pt->normal_;

            if (normal_update < 0.0001 && pt->obs_.size() > 10) {
              pt->is_converged_ = true;
              // visual_converged_point.push_back(pt);
            }
          }
        }
      }
    }

    float score_max = -1000.;
    for (auto it = pt->obs_.begin(), ite = pt->obs_.end(); it != ite; ++it) {
      Feature *ref_patch_temp = *it;
      float *patch_temp = ref_patch_temp->patch_;
      double correlation_sum = 0;
      ref_patch_temp->score_ = 0;
      int count = 0;

      Vector3d pf = ref_patch_temp->T_f_w_ * pt->pos_;
      Vector3d norm_vec =
          ref_patch_temp->T_f_w_.rotation_matrix() * pt->normal_;
      pf.normalize();
      double cos_angle = pf.dot(norm_vec);
      // if(fabs(cos_angle) < 0.86) continue; // 20 degree

      float ref_mean = ref_patch_temp->mean_;
      if (std::abs(ref_patch_temp->mean_) < 1e-6) {
        float ref_sum =
            std::accumulate(patch_temp, patch_temp + patch_size_total, 0.0);
        ref_mean = ref_sum / patch_size_total;
        ref_patch_temp->mean_ = ref_mean;
      }

      for (auto itm = pt->obs_.begin(), itme = pt->obs_.end(); itm != itme;
           ++itm) {
        if ((*itm)->frame_id == ref_patch_temp->frame_id) continue;
        float *patch_cache = (*itm)->patch_;

        float other_mean = (*itm)->mean_;
        if (std::abs((*itm)->mean_) < 1e-6) {
          float other_sum =
              std::accumulate(patch_cache, patch_cache + patch_size_total, 0.0);
          other_mean = other_sum / patch_size_total;
          (*itm)->mean_ = other_mean;
        }

        // Each observation contributes one independent correlation.
        double numerator = 0, reference_energy = 0, other_energy = 0;
        for (int ind = 0; ind < patch_size_total; ind++) {
          numerator +=
              (patch_temp[ind] - ref_mean) * (patch_cache[ind] - other_mean);
          reference_energy +=
              (patch_temp[ind] - ref_mean) * (patch_temp[ind] - ref_mean);
          other_energy +=
              (patch_cache[ind] - other_mean) * (patch_cache[ind] - other_mean);
        }
        // Constant patches contain no photometric evidence.
        if (reference_energy <= 0 || other_energy <= 0) continue;
        correlation_sum +=
            std::abs(numerator / std::sqrt(reference_energy * other_energy));
        ++count;
      }

      if (count == 0) continue;
      const float score = correlation_sum / count + cos_angle;

      ref_patch_temp->score_ = score;

      if (score > score_max) {
        score_max = score;
        pt->ref_patch = ref_patch_temp;
        pt->has_ref_patch_ = true;
      }
    }
  }
}

void VIOManager::ProjectReferencePatches(
    const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode *> &plane_map) {
  if (total_points == 0) return;
  // if(new_frame_->id_ != 2) return; //124

  int patch_size = 25;

  cv::Mat result = cv::Mat::zeros(height, width, CV_8UC1);
  cv::Mat result_normal = cv::Mat::zeros(height, width, CV_8UC1);
  cv::Mat result_dense = cv::Mat::zeros(height, width, CV_8UC1);

  cv::Mat img_photometric_error = new_frame_->img_.clone();

  uchar *it = (uchar *)result.data;
  uchar *it_normal = (uchar *)result_normal.data;
  uchar *it_dense = (uchar *)result_dense.data;

  struct pixel_member {
    Vector2f pixel_pos;
    std::uint8_t pixel_value;
  };

  int num = 0;
  for (int i = 0; i < visual_submap->voxel_points.size(); i++) {
    VisualPoint *pt = visual_submap->voxel_points[i];

    if (pt->is_normal_initialized_) {
      Feature *ref_ftr;
      ref_ftr = pt->ref_patch;
      // Feature* ref_ftr;
      Vector2d pc(new_frame_->WorldToPixel(pt->pos_));
      Vector2d pc_prior(new_frame_->WorldToPixelWithPrior(pt->pos_));

      Vector3d norm_vec(ref_ftr->T_f_w_.rotation_matrix() * pt->normal_);
      Vector3d pf(ref_ftr->T_f_w_ * pt->pos_);

      if (pf.dot(norm_vec) < 0) norm_vec = -norm_vec;

      // norm_vec << norm_vec(1), norm_vec(0), norm_vec(2);
      cv::Mat img_cur = new_frame_->img_;
      cv::Mat img_ref = ref_ftr->img_;

      Sophus::SE3 T_cur_ref = new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse();
      Eigen::Matrix2d A_cur_ref;
      GetHomographyWarpMatrix(*cam, ref_ftr->px_, pf, norm_vec, T_cur_ref, 0,
                              A_cur_ref);

      // const Eigen::Matrix2f A_ref_cur = A_cur_ref.inverse().cast<float>();
      int search_level = SelectSearchLevel(A_cur_ref.inverse(), 2);

      double D = A_cur_ref.determinant();
      if (D > 3) continue;

      num++;

      cv::Mat ref_cur_combine_temp;
      int radius = 20;
      cv::hconcat(img_cur, img_ref, ref_cur_combine_temp);
      cv::cvtColor(ref_cur_combine_temp, ref_cur_combine_temp, CV_GRAY2BGR);

      if (!GetImagePatch(img_cur, pc, patch_buffer.data(), 0)) continue;

      float error_est = 0.0;
      float error_gt = 0.0;

      for (int ind = 0; ind < patch_size_total; ind++) {
        error_est +=
            (ref_ftr->inv_expo_time_ * visual_submap->warp_patch[i][ind] -
             state->inv_expo_time * patch_buffer[ind]) *
            (ref_ftr->inv_expo_time_ * visual_submap->warp_patch[i][ind] -
             state->inv_expo_time * patch_buffer[ind]);
      }
      std::string ref_est =
          "ref_est " + std::to_string(1.0 / ref_ftr->inv_expo_time_);
      std::string cur_est =
          "cur_est " + std::to_string(1.0 / state->inv_expo_time);
      std::string cur_propa = "cur_gt " + std::to_string(error_gt);
      std::string cur_optimize = "cur_est " + std::to_string(error_est);

      cv::putText(ref_cur_combine_temp, ref_est,
                  cv::Point2f(ref_ftr->px_[0] + img_cur.cols - 40,
                              ref_ftr->px_[1] + 40),
                  cv::FONT_HERSHEY_COMPLEX, 0.4, cv::Scalar(0, 255, 0), 1, 8,
                  0);

      cv::putText(ref_cur_combine_temp, cur_est,
                  cv::Point2f(pc[0] - 40, pc[1] + 40), cv::FONT_HERSHEY_COMPLEX,
                  0.4, cv::Scalar(0, 255, 0), 1, 8, 0);
      cv::putText(ref_cur_combine_temp, cur_propa,
                  cv::Point2f(pc[0] - 40, pc[1] + 60), cv::FONT_HERSHEY_COMPLEX,
                  0.4, cv::Scalar(0, 0, 255), 1, 8, 0);
      cv::putText(ref_cur_combine_temp, cur_optimize,
                  cv::Point2f(pc[0] - 40, pc[1] + 80), cv::FONT_HERSHEY_COMPLEX,
                  0.4, cv::Scalar(0, 255, 0), 1, 8, 0);

      cv::rectangle(ref_cur_combine_temp,
                    cv::Point2f(ref_ftr->px_[0] + img_cur.cols - radius,
                                ref_ftr->px_[1] - radius),
                    cv::Point2f(ref_ftr->px_[0] + img_cur.cols + radius,
                                ref_ftr->px_[1] + radius),
                    cv::Scalar(0, 0, 255), 1);
      cv::rectangle(ref_cur_combine_temp,
                    cv::Point2f(pc[0] - radius, pc[1] - radius),
                    cv::Point2f(pc[0] + radius, pc[1] + radius),
                    cv::Scalar(0, 255, 0), 1);
      cv::rectangle(ref_cur_combine_temp,
                    cv::Point2f(pc_prior[0] - radius, pc_prior[1] - radius),
                    cv::Point2f(pc_prior[0] + radius, pc_prior[1] + radius),
                    cv::Scalar(255, 255, 255), 1);
      cv::circle(ref_cur_combine_temp,
                 cv::Point2f(ref_ftr->px_[0] + img_cur.cols, ref_ftr->px_[1]),
                 1, cv::Scalar(0, 0, 255), -1, 8);
      cv::circle(ref_cur_combine_temp, cv::Point2f(pc[0], pc[1]), 1,
                 cv::Scalar(0, 255, 0), -1, 8);
      cv::circle(ref_cur_combine_temp, cv::Point2f(pc_prior[0], pc_prior[1]), 1,
                 cv::Scalar(255, 255, 255), -1, 8);
      debug_images_.push_back({std::to_string(new_frame_->id_) + "_" +
                                   std::to_string(ref_ftr->frame_id) + "_" +
                                   std::to_string(num) + ".png",
                               ref_cur_combine_temp.clone()});

      std::vector<std::vector<pixel_member>> pixel_warp_matrix;

      for (int y = 0; y < patch_size; ++y) {
        std::vector<pixel_member> pixel_warp_vec;
        for (int x = 0; x < patch_size; ++x)  //, ++patch_ptr)
        {
          Vector2f px_patch(x - patch_size / 2, y - patch_size / 2);
          px_patch *= (1 << search_level);
          const Vector2f px_ref(px_patch + ref_ftr->px_.cast<float>());
          std::uint8_t pixel_value = (std::uint8_t)livo_atlas::InterpolateGray8(
              img_ref, px_ref[0], px_ref[1]);

          const Vector2f px(A_cur_ref.cast<float>() * px_patch +
                            pc.cast<float>());
          if (px[0] < 0 || px[1] < 0 || px[0] >= img_cur.cols - 1 ||
              px[1] >= img_cur.rows - 1)
            continue;
          else {
            pixel_member pixel_warp;
            pixel_warp.pixel_pos << px[0], px[1];
            pixel_warp.pixel_value = pixel_value;
            pixel_warp_vec.push_back(pixel_warp);
          }
        }
        pixel_warp_matrix.push_back(pixel_warp_vec);
      }

      float x_min = 1000;
      float y_min = 1000;
      float x_max = 0;
      float y_max = 0;

      for (int i = 0; i < pixel_warp_matrix.size(); i++) {
        std::vector<pixel_member> pixel_warp_row = pixel_warp_matrix[i];
        for (int j = 0; j < pixel_warp_row.size(); j++) {
          float x_temp = pixel_warp_row[j].pixel_pos[0];
          float y_temp = pixel_warp_row[j].pixel_pos[1];
          if (x_temp < x_min) x_min = x_temp;
          if (y_temp < y_min) y_min = y_temp;
          if (x_temp > x_max) x_max = x_temp;
          if (y_temp > y_max) y_max = y_temp;
        }
      }
      int x_min_i = floor(x_min);
      int y_min_i = floor(y_min);
      int x_max_i = ceil(x_max);
      int y_max_i = ceil(y_max);
      Eigen::Matrix2f A_cur_ref_Inv = A_cur_ref.inverse().cast<float>();
      for (int i = x_min_i; i < x_max_i; i++) {
        for (int j = y_min_i; j < y_max_i; j++) {
          Eigen::Vector2f pc_temp(i, j);
          Vector2f px_patch = A_cur_ref_Inv * (pc_temp - pc.cast<float>());
          if (px_patch[0] > (-patch_size / 2 * (1 << search_level)) &&
              px_patch[0] < (patch_size / 2 * (1 << search_level)) &&
              px_patch[1] > (-patch_size / 2 * (1 << search_level)) &&
              px_patch[1] < (patch_size / 2 * (1 << search_level))) {
            const Vector2f px_ref(px_patch + ref_ftr->px_.cast<float>());
            std::uint8_t pixel_value =
                (std::uint8_t)livo_atlas::InterpolateGray8(img_ref, px_ref[0],
                                                           px_ref[1]);
            it_normal[width * j + i] = pixel_value;
          }
        }
      }
    }
  }
  for (int i = 0; i < visual_submap->voxel_points.size(); i++) {
    VisualPoint *pt = visual_submap->voxel_points[i];

    if (!pt->is_normal_initialized_) continue;

    Feature *ref_ftr;
    Vector2d pc(new_frame_->WorldToPixel(pt->pos_));
    ref_ftr = pt->ref_patch;

    Eigen::Matrix2d A_cur_ref;
    GetAffineWarpMatrix(*cam, ref_ftr->px_, ref_ftr->f_,
                        (ref_ftr->CameraPositionInWorld() - pt->pos_).norm(),
                        new_frame_->T_f_w_ * ref_ftr->T_f_w_.inverse(), 0, 0,
                        patch_size_half, A_cur_ref);
    int search_level = SelectSearchLevel(A_cur_ref.inverse(), 2);
    double D = A_cur_ref.determinant();
    if (D > 3) continue;

    cv::Mat img_cur = new_frame_->img_;
    cv::Mat img_ref = ref_ftr->img_;
    for (int y = 0; y < patch_size; ++y) {
      for (int x = 0; x < patch_size; ++x)  //, ++patch_ptr)
      {
        Vector2f px_patch(x - patch_size / 2, y - patch_size / 2);
        px_patch *= (1 << search_level);
        const Vector2f px_ref(px_patch + ref_ftr->px_.cast<float>());
        std::uint8_t pixel_value = (std::uint8_t)livo_atlas::InterpolateGray8(
            img_ref, px_ref[0], px_ref[1]);

        const Vector2f px(A_cur_ref.cast<float>() * px_patch +
                          pc.cast<float>());
        if (px[0] < 0 || px[1] < 0 || px[0] >= img_cur.cols - 1 ||
            px[1] >= img_cur.rows - 1)
          continue;
        else {
          int col = int(px[0]);
          int row = int(px[1]);
          it[width * row + col] = pixel_value;
        }
      }
    }
  }
  cv::Mat ref_cur_combine;
  cv::Mat ref_cur_combine_normal;
  cv::Mat ref_cur_combine_error;

  cv::hconcat(result, new_frame_->img_, ref_cur_combine);
  cv::hconcat(result_normal, new_frame_->img_, ref_cur_combine_normal);

  cv::cvtColor(ref_cur_combine, ref_cur_combine, CV_GRAY2BGR);
  cv::cvtColor(ref_cur_combine_normal, ref_cur_combine_normal, CV_GRAY2BGR);
  cv::absdiff(img_photometric_error, result_normal, img_photometric_error);
  cv::hconcat(img_photometric_error, new_frame_->img_, ref_cur_combine_error);

  const std::string name = std::to_string(new_frame_->id_) + "_0_";
  debug_images_.push_back({name + ".png", ref_cur_combine});
  debug_images_.push_back({name + "photometric.png", ref_cur_combine_error});
  debug_images_.push_back({name + "normal.png", ref_cur_combine_normal});
}

void VIOManager::PrecomputeReferencePatches(int level) {
  if (total_points == 0) return;
  Eigen::Matrix<double, (1), (2)> Jimg;
  Eigen::Matrix<double, (2), (3)> Jdpi;
  Eigen::Matrix<double, (1), (3)> Jdphi, Jdp, JdR, Jdt;

  const int H_DIM = total_points * patch_size_total;

  H_sub_inv.resize(H_DIM, 6);
  H_sub_inv.setZero();
  Matrix3d p_w_hat;

  for (int i = 0; i < total_points; i++) {
    VisualPoint *pt = visual_submap->voxel_points[i];
    if (pt == nullptr || pt->ref_patch == nullptr) continue;
    const cv::Mat &img = pt->ref_patch->img_;
    const int sampling_level = level + visual_submap->search_levels[i];
    const auto origin = PatchOrigin(img, pt->ref_patch->px_, sampling_level,
                                    patch_size_half, 1);
    if (!origin) continue;
    const int scale = 1 << sampling_level;
    const auto stride = static_cast<std::ptrdiff_t>(img.step[0]);

    double depth((pt->pos_ - pt->ref_patch->CameraPositionInWorld()).norm());
    Vector3d pf = pt->ref_patch->f_ * depth;
    if (!pf.allFinite() || pf.z() <= 0) continue;
    Vector2d pc = pt->ref_patch->px_;
    Matrix3d R_ref_w = pt->ref_patch->T_f_w_.rotation_matrix();

    ComputeProjectionJacobian(pf, Jdpi);
    p_w_hat << 0.0, -pt->pos_[2], pt->pos_[1], pt->pos_[2], 0.0, -pt->pos_[0],
        -pt->pos_[1], pt->pos_[0], 0.0;

    const double u_ref = pc[0];
    const double v_ref = pc[1];
    const int u_ref_i = origin->x();
    const int v_ref_i = origin->y();
    const float subpix_u_ref = (u_ref - u_ref_i) / scale;
    const float subpix_v_ref = (v_ref - v_ref_i) / scale;
    const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
    const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
    const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
    const float w_ref_br = subpix_u_ref * subpix_v_ref;

    for (int x = 0; x < patch_size; x++) {
      std::uint8_t *img_ptr =
          (std::uint8_t *)img.data +
          (v_ref_i + x * scale - patch_size_half * scale) * stride + u_ref_i -
          patch_size_half * scale;
      for (int y = 0; y < patch_size; ++y, img_ptr += scale) {
        float du =
            0.5f * ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] +
                     w_ref_bl * img_ptr[scale * stride + scale] +
                     w_ref_br * img_ptr[scale * stride + scale * 2]) -
                    (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] +
                     w_ref_bl * img_ptr[scale * stride - scale] +
                     w_ref_br * img_ptr[scale * stride]));
        float dv = 0.5f * ((w_ref_tl * img_ptr[scale * stride] +
                            w_ref_tr * img_ptr[scale + scale * stride] +
                            w_ref_bl * img_ptr[stride * scale * 2] +
                            w_ref_br * img_ptr[stride * scale * 2 + scale]) -
                           (w_ref_tl * img_ptr[-scale * stride] +
                            w_ref_tr * img_ptr[-scale * stride + scale] +
                            w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

        Jimg << du, dv;
        Jimg = Jimg * (1.0 / scale);

        JdR = Jimg * Jdpi * R_ref_w * p_w_hat;
        Jdt = -Jimg * Jdpi * R_ref_w;

        H_sub_inv.block<1, 6>(i * patch_size_total + x * patch_size + y, 0)
            << JdR,
            Jdt;
      }
    }
  }
  has_ref_patch_cache = true;
}

void VIOManager::UpdateStateInverse(cv::Mat img, int level) {
  if (total_points == 0) return;
  FilterState old_state = (*state);
  Vector2d pc;
  Eigen::Matrix<double, (1), (2)> Jimg;
  Eigen::Matrix<double, (2), (3)> Jdpi;
  Eigen::Matrix<double, (1), (3)> Jdphi, Jdp, JdR, Jdt;
  Eigen::VectorXd z;
  Eigen::MatrixXd H_sub;
  bool EKF_end = false;
  float last_error = std::numeric_limits<float>::max();
  Matrix3d P_wi_hat;
  bool z_init = true;
  const int H_DIM = total_points * patch_size_total;

  z.resize(H_DIM);
  z.setZero();

  H_sub.resize(H_DIM, 6);
  H_sub.setZero();

  for (int iteration = 0; iteration < max_iterations; iteration++) {
    double count_outlier = 0;
    if (has_ref_patch_cache == false) PrecomputeReferencePatches(level);
    H_sub.setZero();
    z.setZero();
    const auto stride = static_cast<std::ptrdiff_t>(img.step[0]);
    int n_meas = 0;
    float error = 0.0;
    Matrix3d Rwi(state->rot_end);
    Vector3d Pwi(state->pos_end);
    P_wi_hat << 0.0, -Pwi[2], Pwi[1], Pwi[2], 0.0, -Pwi[0], -Pwi[1], Pwi[0],
        0.0;
    Rcw = Rci * Rwi.transpose();
    Pcw = -Rci * Rwi.transpose() * Pwi + Pci;

    Matrix3d p_hat;

    for (int i = 0; i < total_points; i++) {
      float patch_error = 0.0;

      VisualPoint *pt = visual_submap->voxel_points[i];

      if (pt == nullptr || pt->ref_patch == nullptr) continue;
      const int sampling_level = level + visual_submap->search_levels[i];
      if (!PatchOrigin(pt->ref_patch->img_, pt->ref_patch->px_, sampling_level,
                       patch_size_half, 1))
        continue;
      Vector3d pf = Rcw * pt->pos_ + Pcw;
      if (!pf.allFinite() || pf.z() <= 0) continue;
      pc = cam->Project(pf);
      const auto origin = PatchOrigin(img, pc, sampling_level, patch_size_half);
      if (!origin) continue;
      const int scale = 1 << sampling_level;

      const double u_ref = pc[0];
      const double v_ref = pc[1];
      const int u_ref_i = origin->x();
      const int v_ref_i = origin->y();
      const float subpix_u_ref = (u_ref - u_ref_i) / scale;
      const float subpix_v_ref = (v_ref - v_ref_i) / scale;
      const float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
      const float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
      const float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
      const float w_ref_br = subpix_u_ref * subpix_v_ref;

      // Retrieved pyramid patches stay unchanged during estimation.
      const std::vector<float>& warped_patch = visual_submap->warp_patch[i];
      for (int x = 0; x < patch_size; x++) {
        std::uint8_t *img_ptr =
            (std::uint8_t *)img.data +
            (v_ref_i + x * scale - patch_size_half * scale) * stride + u_ref_i -
            patch_size_half * scale;
        for (int y = 0; y < patch_size; ++y, img_ptr += scale) {
          double res =
              w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] +
              w_ref_bl * img_ptr[scale * stride] +
              w_ref_br * img_ptr[scale * stride + scale] -
              warped_patch[patch_size_total * level + x * patch_size + y];
          z(i * patch_size_total + x * patch_size + y) = res;
          patch_error += res * res;
          Eigen::Matrix<double, (1), (3)> J_dR = H_sub_inv.block<1, 3>(
              i * patch_size_total + x * patch_size + y, 0);
          Eigen::Matrix<double, (1), (3)> J_dt = H_sub_inv.block<1, 3>(
              i * patch_size_total + x * patch_size + y, 3);
          JdR = J_dR * Rwi + J_dt * P_wi_hat * Rwi;
          Jdt = J_dt * Rwi;
          H_sub.block<1, 6>(i * patch_size_total + x * patch_size + y, 0)
              << JdR,
              Jdt;
          n_meas++;
        }
      }
      visual_submap->errors[i] = patch_error;
      error += patch_error;
    }

    if (n_meas == 0) break;
    error = error / n_meas;

    if (error <= last_error) {
      old_state = (*state);
      last_error = error;

      auto &&H_sub_T = H_sub.transpose();
      H_T_H.setZero();
      G.setZero();
      H_T_H.block<6, 6>(0, 0) = H_sub_T * H_sub;
      Eigen::Matrix<double, (kStateDimension), (kStateDimension)> &&K_1 =
          (H_T_H + (state->cov / img_point_cov).inverse()).inverse();
      auto &&HTz = H_sub_T * z;
      auto vec = (*state_propagat) - (*state);
      G.block<kStateDimension, 6>(0, 0) =
          K_1.block<kStateDimension, 6>(0, 0) * H_T_H.block<6, 6>(0, 0);
      auto solution = -K_1.block<kStateDimension, 6>(0, 0) * HTz + vec -
                      G.block<kStateDimension, 6>(0, 0) * vec.block<6, 1>(0, 0);
      (*state) += solution;
      auto &&rot_add = solution.block<3, 1>(0, 0);
      auto &&t_add = solution.block<3, 1>(3, 0);

      if ((rot_add.norm() * 57.3f < 0.001f) &&
          (t_add.norm() * 100.0f < 0.001f)) {
        EKF_end = true;
      }
    } else {
      (*state) = old_state;
      EKF_end = true;
    }

    if (iteration == max_iterations || EKF_end) break;
  }
}

void VIOManager::UpdateState(cv::Mat img, int level) {
  if (total_points == 0) return;
  FilterState old_state = (*state);

  Eigen::VectorXd z;
  Eigen::MatrixXd H_sub;
  bool EKF_end = false;
  float last_error = std::numeric_limits<float>::max();

  const int H_DIM = total_points * patch_size_total;
  z.resize(H_DIM);
  H_sub.resize(H_DIM, 7);
  std::vector<float> patch_errors(total_points);
  std::vector<int> patch_measurements(total_points);

  for (int iteration = 0; iteration < max_iterations; iteration++) {
    z.setZero();
    H_sub.setZero();
    std::fill(patch_errors.begin(), patch_errors.end(), 0.0f);
    std::fill(patch_measurements.begin(), patch_measurements.end(), 0);

    Matrix3d Rwi(state->rot_end);
    Vector3d Pwi(state->pos_end);
    Rcw = Rci * Rwi.transpose();
    Pcw = -Rci * Rwi.transpose() * Pwi + Pci;
    Jdp_dt = Rci * Rwi.transpose();

    float error = 0.0;
    int n_meas = 0;
#ifdef LIVO_ATLAS_HAS_OPENMP
#pragma omp parallel for num_threads(openmp_threads_) if(openmp_threads_ > 1)
#endif
    for (int i = 0; i < total_points; i++) {
      Eigen::Matrix<double, (1), (2)> Jimg;
      Eigen::Matrix<double, (2), (3)> Jdpi;
      Eigen::Matrix<double, (1), (3)> Jdphi, Jdp, JdR, Jdt;

      float patch_error = 0.0;
      int search_level = visual_submap->search_levels[i];
      int pyramid_level = level + search_level;

      VisualPoint *pt = visual_submap->voxel_points[i];

      if (pt == nullptr) continue;

      Vector3d pf = Rcw * pt->pos_ + Pcw;
      if (!pf.allFinite() || pf.z() <= 0) continue;
      Vector2d pc = cam->Project(pf);
      const auto origin =
          PatchOrigin(img, pc, pyramid_level, patch_size_half, 1);
      if (!origin) continue;
      const int scale = 1 << pyramid_level;
      const float inv_scale = 1.0f / scale;
      const auto stride = static_cast<std::ptrdiff_t>(img.step[0]);

      ComputeProjectionJacobian(pf, Jdpi);
      Matrix3d p_hat;
      p_hat << 0.0, -pf[2], pf[1], pf[2], 0.0, -pf[0], -pf[1], pf[0], 0.0;

      const double u_ref = pc[0];
      const double v_ref = pc[1];
      const int u_ref_i = origin->x();
      const int v_ref_i = origin->y();
      float subpix_u_ref = (u_ref - u_ref_i) / scale;
      float subpix_v_ref = (v_ref - v_ref_i) / scale;
      float w_ref_tl = (1.0 - subpix_u_ref) * (1.0 - subpix_v_ref);
      float w_ref_tr = subpix_u_ref * (1.0 - subpix_v_ref);
      float w_ref_bl = (1.0 - subpix_u_ref) * subpix_v_ref;
      float w_ref_br = subpix_u_ref * subpix_v_ref;

      // Retrieved pyramid patches stay unchanged during estimation.
      const std::vector<float>& warped_patch = visual_submap->warp_patch[i];
      double inv_ref_expo = visual_submap->inv_expo_list[i];

      for (int x = 0; x < patch_size; x++) {
        std::uint8_t *img_ptr =
            (std::uint8_t *)img.data +
            (v_ref_i + x * scale - patch_size_half * scale) * stride + u_ref_i -
            patch_size_half * scale;
        for (int y = 0; y < patch_size; ++y, img_ptr += scale) {
          float du =
              0.5f *
              ((w_ref_tl * img_ptr[scale] + w_ref_tr * img_ptr[scale * 2] +
                w_ref_bl * img_ptr[scale * stride + scale] +
                w_ref_br * img_ptr[scale * stride + scale * 2]) -
               (w_ref_tl * img_ptr[-scale] + w_ref_tr * img_ptr[0] +
                w_ref_bl * img_ptr[scale * stride - scale] +
                w_ref_br * img_ptr[scale * stride]));
          float dv =
              0.5f * ((w_ref_tl * img_ptr[scale * stride] +
                       w_ref_tr * img_ptr[scale + scale * stride] +
                       w_ref_bl * img_ptr[stride * scale * 2] +
                       w_ref_br * img_ptr[stride * scale * 2 + scale]) -
                      (w_ref_tl * img_ptr[-scale * stride] +
                       w_ref_tr * img_ptr[-scale * stride + scale] +
                       w_ref_bl * img_ptr[0] + w_ref_br * img_ptr[scale]));

          Jimg << du, dv;
          Jimg = Jimg * state->inv_expo_time;
          Jimg = Jimg * inv_scale;
          Jdphi = Jimg * Jdpi * p_hat;
          Jdp = -Jimg * Jdpi;
          JdR = Jdphi * Jdphi_dR + Jdp * Jdp_dR;
          Jdt = Jdp * Jdp_dt;

          double cur_value = w_ref_tl * img_ptr[0] + w_ref_tr * img_ptr[scale] +
                             w_ref_bl * img_ptr[scale * stride] +
                             w_ref_br * img_ptr[scale * stride + scale];
          double res =
              state->inv_expo_time * cur_value -
              inv_ref_expo *
                  warped_patch[patch_size_total * level + x * patch_size + y];

          z(i * patch_size_total + x * patch_size + y) = res;

          patch_error += res * res;

          if (exposure_estimate_en) {
            H_sub.block<1, 7>(i * patch_size_total + x * patch_size + y, 0)
                << JdR,
                Jdt, cur_value;
          } else {
            H_sub.block<1, 6>(i * patch_size_total + x * patch_size + y, 0)
                << JdR,
                Jdt;
          }
        }
      }
      visual_submap->errors[i] = patch_error;
      patch_errors[i] = patch_error;
      patch_measurements[i] = patch_size_total;
    }
    // The error controls EKF termination. Sum in observation order so worker
    // scheduling and team size cannot change the selected state or loop map.
    for (int i = 0; i < total_points; ++i) {
      error += patch_errors[i];
      n_meas += patch_measurements[i];
    }

    if (n_meas == 0) break;
    error = error / n_meas;

    //           << "\t last_error = " << last_error
    //           << "\t new_error = " << error
    //           << std::endl;

    if (error <= last_error) {
      old_state = (*state);
      last_error = error;

      // K = (H.transpose() / img_point_cov * H +
      // state->cov.inverse()).inverse() * H.transpose() / img_point_cov; auto
      // vec = (*state_propagat) - (*state); G = K*H;
      // (*state) += (-K*z + vec - G*vec);

      auto &&H_sub_T = H_sub.transpose();
      H_T_H.setZero();
      G.setZero();
      H_T_H.block<7, 7>(0, 0) = H_sub_T * H_sub;
      Eigen::Matrix<double, (kStateDimension), (kStateDimension)> &&K_1 =
          (H_T_H + (state->cov / img_point_cov).inverse()).inverse();
      auto &&HTz = H_sub_T * z;
      // K = K_1.block<DIM_STATE,6>(0,0) * H_sub_T;
      auto vec = (*state_propagat) - (*state);
      G.block<kStateDimension, 7>(0, 0) =
          K_1.block<kStateDimension, 7>(0, 0) * H_T_H.block<7, 7>(0, 0);
      Eigen::Matrix<double, (kStateDimension), (1)> solution =
          -K_1.block<kStateDimension, 7>(0, 0) * HTz + vec -
          G.block<kStateDimension, 7>(0, 0) * vec.block<7, 1>(0, 0);

      (*state) += solution;
      auto &&rot_add = solution.block<3, 1>(0, 0);
      auto &&t_add = solution.block<3, 1>(3, 0);

      auto &&expo_add = solution.block<1, 1>(6, 0);
      // if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f <
      // 0.001f) && (expo_add.norm() < 0.001f)) EKF_end = true;
      if ((rot_add.norm() * 57.3f < 0.001f) && (t_add.norm() * 100.0f < 0.001f))
        EKF_end = true;
    } else {
      (*state) = old_state;
      EKF_end = true;
    }

    if (iteration == max_iterations || EKF_end) break;
  }
}

void VIOManager::UpdateFrameState(FilterState state) {
  Matrix3d Rwi(state.rot_end);
  Vector3d Pwi(state.pos_end);
  Rcw = Rci * Rwi.transpose();
  Pcw = -Rci * Rwi.transpose() * Pwi + Pci;
  new_frame_->T_f_w_ = Sophus::SE3(Rcw, Pcw);
}

void VIOManager::DrawTrackedPoints() {
  int total_points = visual_submap->voxel_points.size();
  if (total_points == 0) return;
  // int inlier_count = 0;
  // for (int i = 0; i < img_cp.rows / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Poaint2f(0, grid_size * i), cv::Point2f(img_cp.cols,
  //   grid_size * i), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  // for (int i = 0; i < img_cp.cols / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Point2f(grid_size * i, 0), cv::Point2f(grid_size *
  //   i, img_cp.rows), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  // for (int i = 0; i < img_cp.rows / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Point2f(0, grid_size * i), cv::Point2f(img_cp.cols,
  //   grid_size * i), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  // for (int i = 0; i < img_cp.cols / grid_size; i++)
  // {
  //   cv::line(img_cp, cv::Point2f(grid_size * i, 0), cv::Point2f(grid_size *
  //   i, img_cp.rows), cv::Scalar(255, 255, 255), 1, CV_AA);
  // }
  for (int i = 0; i < total_points; i++) {
    VisualPoint *pt = visual_submap->voxel_points[i];
    Vector2d pc(new_frame_->WorldToPixel(pt->pos_));

    if (visual_submap->errors[i] <= visual_submap->propa_errors[i]) {
      // inlier_count++;
      cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 7, cv::Scalar(0, 255, 0),
                 -1, 8);  // Green Sparse Align tracked
    } else {
      cv::circle(img_cp, cv::Point2f(pc[0], pc[1]), 7, cv::Scalar(255, 0, 0),
                 -1, 8);  // Blue Sparse Align tracked
    }
  }
  // std::string text = std::to_string(inlier_count) + " " +
  // std::to_string(total_points); cv::Point2f origin; origin.x = img_cp.cols -
  // 110; origin.y = 20; cv::putText(img_cp, text, origin,
  // cv::FONT_HERSHEY_COMPLEX, 0.7, cv::Scalar(0, 255, 0), 2, 8, 0);
}

void VIOManager::ProcessFrame(
    cv::Mat &img, std::vector<PointWithCovariance> &pg,
    const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode *> &feat_map,
    double img_time) {
  ProcessFrame(img, pg, feat_map, img_time, nullptr);
}

void VIOManager::ProcessFrame(
    cv::Mat& img, std::vector<PointWithCovariance>& pg,
    const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*>& feat_map,
    double img_time, VioTiming* timing) {
  if (timing) *timing = {};
  TicToc timer(timing != nullptr);
  debug_images_.clear();
  if (width != img.cols || height != img.rows) {
    cv::resize(img, img,
               cv::Size(img.cols * image_resize_factor,
                        img.rows * image_resize_factor),
               0, 0, CV_INTER_LINEAR);
  }
  img_rgb = img.clone();
  img_cp = img.clone();
  if (img.channels() == 3) cv::cvtColor(img, img, CV_BGR2GRAY);
  new_frame_.reset(new Frame(cam, img));
  UpdateFrameState(*state);
  ResetGrid();
  if (timing) {
    timing->image_preparation_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }
  RetrieveFromVisualSparseMap(img, pg, feat_map);
  if (timing) {
    timing->map_retrieval_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }
  ComputeJacobianAndUpdateEkf(img);
  if (timing) {
    timing->state_estimation_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }
  GenerateVisualMapPoints(img, pg);
  if (timing) {
    timing->map_update_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }
  DrawTrackedPoints();
  if (plot_flag) ProjectReferencePatches(feat_map);
  if (timing) {
    timing->visualization_seconds = timer.Toc() / 1000.0;
    timer.Tic();
  }
  UpdateVisualMapPoints(img);
  UpdateReferencePatches(feat_map);
  if (timing) timing->map_update_seconds += timer.Toc() / 1000.0;
}

}  // namespace livo_atlas
