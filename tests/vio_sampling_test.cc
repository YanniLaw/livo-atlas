#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <stdexcept>
#include <vector>

#include "livo_atlas/camera/pinhole_camera.h"
#include "livo_atlas/frontend/vision/feature.h"
#include "livo_atlas/frontend/vision/vio.h"

namespace livo_atlas {
namespace {

class VioSamplingTest : public ::testing::Test {
 protected:
  void SetUp() override {
    manager_.cam = &camera_;
    manager_.state = &state_;
    manager_.state_propagat = &prior_;
    manager_.grid_size = 32;
    manager_.raycast_en = false;
    manager_.patch_size = 8;
    manager_.patch_pyramid_level = 4;
    manager_.max_iterations = 1;
    manager_.img_point_cov = 100;
    manager_.exposure_estimate_en = true;
    manager_.inverse_composition_en = false;
    manager_.SetImuFromLidarExtrinsic(Vector3d::Zero(), Matrix3d::Identity());
    manager_.SetLidarToCameraExtrinsic(RigidTransform{});
    manager_.InitializeVio();
    manager_.total_points = 1;
    manager_.visual_submap->voxel_points = {&point_};
    manager_.visual_submap->search_levels = {2};
    manager_.visual_submap->warp_patch = {std::vector<float>(256, 10)};
    manager_.visual_submap->inv_expo_list = {1};
    manager_.visual_submap->errors = {0};
    manager_.G.setZero();
  }

  FilterState Update(int pixel, int level, std::uint8_t padding,
                     bool update_covariance = false) {
    state_ = FilterState();
    prior_ = state_;
    point_.pos_ = Vector3d((pixel - 256.0) / 200, (pixel - 256.0) / 200, 1);
    // Defined adjacent storage exposes reads beyond the logical image without
    // relying on a particular allocator or an actual out-of-allocation read.
    constexpr int kPadding = 192 * 512;
    std::vector<std::uint8_t> storage(512 * 512 + 2 * kPadding, padding);
    cv::Mat image(512, 512, CV_8UC1, storage.data() + kPadding);
    image.setTo(20);
    if (update_covariance) {
      manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
      manager_.ComputeJacobianAndUpdateEkf(image);
    } else {
      manager_.UpdateState(image, level);
    }
    return state_;
  }

  livo_atlas::PinholeCamera camera_{
      {"Pinhole", 512, 512, 1, 200, 200, 256, 256, {}}};
  VisualPoint point_{Vector3d(0, 0, 1)};
  FilterState state_;
  FilterState prior_;
  VIOManager manager_;
};

TEST_F(VioSamplingTest, UnsafeCoarsePatchIgnoresAdjacentStorage) {
  for (std::uint8_t padding : {0, 255}) {
    SCOPED_TRACE(static_cast<int>(padding));
    const FilterState result = Update(96, 3, padding);
    EXPECT_TRUE(result.rot_end.isIdentity(0));
    EXPECT_TRUE(result.pos_end.isZero(0));
    EXPECT_TRUE(result.vel_end.isZero(0));
    EXPECT_DOUBLE_EQ(result.inv_expo_time, 1);
    EXPECT_TRUE(result.cov.isApprox(FilterState().cov, 0));
  }
}

TEST_F(VioSamplingTest, ProcessesFineLevelForSamePoint) {
  const FilterState result = Update(96, 0, 255);
  EXPECT_GT(result.inv_expo_time, 0.5);
  EXPECT_LT(result.inv_expo_time, 1);
}

TEST_F(VioSamplingTest, DoesNotGeneratePointsBehindCamera) {
  cv::Mat image(512, 512, CV_8UC1);
  for (int y = 0; y < image.rows; ++y) {
    for (int x = 0; x < image.cols; ++x) {
      image.at<std::uint8_t>(y, x) = (x * y + 17 * x) % 251;
    }
  }
  manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
  manager_.ResetGrid();
  std::vector<PointWithCovariance> points(12);
  for (auto& point : points) {
    point.point_w = Vector3d(0, 0, -4);
    point.normal = Vector3d::UnitZ();
  }
  manager_.GenerateVisualMapPoints(image, points);
  EXPECT_TRUE(manager_.feat_map.empty());
}

TEST(VioSamplingConfigTest, PartialGridCoversAcceptedPixels) {
  PinholeCamera camera({"Pinhole", 1280, 1024, 1, 200, 200, 640, 512, {}});
  VIOManager manager;
  manager.cam = &camera;
  manager.grid_size = 100;
  manager.patch_size = 10;
  manager.patch_pyramid_level = 3;
  manager.raycast_en = true;
  manager.SetImuFromLidarExtrinsic(Vector3d::Zero(), Matrix3d::Identity());
  manager.SetLidarToCameraExtrinsic(RigidTransform{});
  manager.InitializeVio();
  EXPECT_EQ(manager.grid_n_width, 13);
  EXPECT_EQ(manager.grid_n_height, 11);
  EXPECT_EQ(manager.length, 143);
  ASSERT_EQ(manager.rays_with_sample_points.size(), 143u);
  const Vector2d last_pixel =
      camera.Project(manager.rays_with_sample_points.back().front());
  EXPECT_GE(last_pixel.x(), 0);
  EXPECT_GE(last_pixel.y(), 0);
  EXPECT_LT(last_pixel.x(), camera.width());
  EXPECT_LT(last_pixel.y(), camera.height());
}

TEST_F(VioSamplingTest, ProcessesSafeCoarsePatch) {
  const FilterState result = Update(256, 3, 255);
  EXPECT_GT(result.inv_expo_time, 0.5);
  EXPECT_LT(result.inv_expo_time, 1);
}

TEST_F(VioSamplingTest, AllInvalidPatchesPreserveCovariance) {
  manager_.patch_pyramid_level = 1;
  manager_.G
      .setIdentity();  // A previous frame's information must not be reused.
  const FilterState result = Update(-144, 0, 255, true);
  EXPECT_TRUE(result.rot_end.isIdentity(0));
  EXPECT_TRUE(result.pos_end.isZero(0));
  EXPECT_DOUBLE_EQ(result.inv_expo_time, 1);
  EXPECT_TRUE(result.cov.isApprox(FilterState().cov, 0));
}

TEST_F(VioSamplingTest, InverseWithoutReferencePreservesState) {
  manager_.inverse_composition_en = true;
  manager_.patch_pyramid_level = 1;
  point_.ref_patch = nullptr;
  const auto result = Update(256, 0, 255, true);
  EXPECT_TRUE(result.rot_end.isIdentity(0));
  EXPECT_TRUE(result.pos_end.isZero(0));
  EXPECT_TRUE(result.cov.isApprox(FilterState().cov, 0));
}

TEST_F(VioSamplingTest, InverseUnsafePatchIgnoresAdjacentStorage) {
  manager_.inverse_composition_en = true;
  manager_.patch_pyramid_level = 1;
  const cv::Mat reference_image(512, 512, CV_8UC1, cv::Scalar(20));
  Feature reference(&point_, new float[64]{}, Vector2d(256, 256),
                    Vector3d::UnitZ(), Sophus::SE3(), 0);
  reference.img_ = reference_image;
  point_.ref_patch = &reference;
  for (const auto padding : {0, 255}) {
    const auto result = Update(2, 0, padding, true);
    EXPECT_TRUE(result.rot_end.isIdentity(0));
    EXPECT_TRUE(result.pos_end.isZero(0));
    EXPECT_TRUE(result.cov.isApprox(FilterState().cov, 0));
  }
}

TEST_F(VioSamplingTest, InverseCoarsePatchIncludesSearchLevel) {
  cv::Mat image(512, 512, CV_8UC1);
  for (int row = 0; row < image.rows; ++row) {
    for (int col = 0; col < image.cols; ++col) {
      image.at<std::uint8_t>(row, col) = (row * 11 + col * 7) % 251;
    }
  }
  point_.pos_ = Vector3d(-0.8, -0.8, 1);
  Feature reference(&point_, new float[64]{}, Vector2d(256, 256),
                    Vector3d::UnitZ(),
                    Sophus::SE3(Matrix3d::Identity(), Vector3d(.8, .8, 0)), 0);
  reference.img_ = image;
  point_.ref_patch = &reference;
  manager_.has_ref_patch_cache = false;
  manager_.UpdateStateInverse(image, 3);
  EXPECT_TRUE(state_.rot_end.isIdentity(0));
  EXPECT_TRUE(state_.pos_end.isZero(0));
  EXPECT_TRUE(manager_.G.isZero(0));
  EXPECT_TRUE(state_.cov.isApprox(prior_.cov, 0));

  state_ = prior_;
  manager_.has_ref_patch_cache = false;
  manager_.UpdateStateInverse(image, 0);
  EXPECT_GT(manager_.G.norm(), 0);
}

TEST_F(VioSamplingTest, ImagePatchUsesStrideAndRejectsBeforeWriting) {
  cv::Mat storage(12, 16, CV_8UC1);
  for (int y = 0; y < storage.rows; ++y) {
    for (int x = 0; x < storage.cols; ++x) {
      storage.at<std::uint8_t>(y, x) = x * 3 + y * 4;
    }
  }
  const cv::Mat roi = storage(cv::Rect(2, 1, 10, 10));
  std::array<float, 64> strided, contiguous;
  ASSERT_TRUE(manager_.GetImagePatch(roi, Vector2d(5, 5), strided.data(), 0));
  ASSERT_TRUE(manager_.GetImagePatch(roi.clone(), Vector2d(5, 5),
                                     contiguous.data(), 0));
  EXPECT_EQ(strided, contiguous);
  strided.fill(-1);
  EXPECT_FALSE(manager_.GetImagePatch(roi, Vector2d(1, 1), strided.data(), 0));
  EXPECT_TRUE(std::all_of(strided.begin(), strided.end(),
                          [](float value) { return value == -1; }));
}

TEST_F(VioSamplingTest, BilinearAnchorKeepsDoublePrecisionAtImageEdge) {
  auto storage = std::make_unique<std::uint8_t[]>(64 * 64);
  cv::Mat image(64, 64, CV_8UC1, storage.get());
  for (int row = 0; row < 64; ++row)
    for (int col = 0; col < 64; ++col)
      image.at<std::uint8_t>(row, col) = row + col;
  std::array<float, 64> patch;
  ASSERT_TRUE(manager_.GetImagePatch(image, Vector2d::Constant(59.9999999),
                                     patch.data(), 0));
  EXPECT_NEAR(patch.back(), 126, 1e-4);
}

TEST_F(VioSamplingTest, GradientAnchorKeepsDoublePrecisionAtImageEdge) {
  auto storage = std::make_unique<std::uint8_t[]>(512 * 512);
  cv::Mat image(512, 512, CV_8UC1, storage.get());
  image.setTo(20);
  manager_.visual_submap->search_levels = {0};
  const double pixel = 506.9999999;
  point_.pos_ = Vector3d((pixel - 256) / 200, (pixel - 256) / 200, 1);
  manager_.UpdateState(image, 0);
  EXPECT_TRUE(state_.pos_end.allFinite());

  Feature reference(&point_, new float[64]{}, Vector2d::Constant(pixel),
                    camera_.Unproject(Vector2d::Constant(pixel)), Sophus::SE3(),
                    0);
  reference.img_ = image;
  point_.ref_patch = &reference;
  manager_.PrecomputeReferencePatches(0);
  EXPECT_TRUE(manager_.H_sub_inv.allFinite());
}

TEST_F(VioSamplingTest, InverseAnchorKeepsDoublePrecisionAtImageEdge) {
  auto storage = std::make_unique<std::uint8_t[]>(512 * 512);
  cv::Mat image(512, 512, CV_8UC1, storage.get());
  image.setTo(20);
  manager_.visual_submap->search_levels = {0};
  const double pixel = 507.9999999;
  point_.pos_ = Vector3d((pixel - 256) / 200, (pixel - 256) / 200, 1);
  Feature reference(&point_, new float[64]{}, Vector2d(256, 256),
                    Vector3d::UnitZ(), Sophus::SE3(), 0);
  reference.img_ = image;
  point_.ref_patch = &reference;
  manager_.has_ref_patch_cache = false;
  manager_.UpdateStateInverse(image, 0);
  EXPECT_TRUE(state_.pos_end.allFinite());
}

TEST_F(VioSamplingTest, GenerationRejectsUnboundedProjections) {
  const cv::Mat image(512, 512, CV_8UC1, cv::Scalar(20));
  manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
  manager_.ResetGrid();
  std::vector<PointWithCovariance> points(12);
  for (auto& point : points) {
    point.point_w = Vector3d(10, 0, 1e-9);
    point.normal = Vector3d::UnitZ();
  }
  manager_.visual_submap->add_from_voxel_map = points;
  manager_.GenerateVisualMapPoints(image, points);
  EXPECT_TRUE(manager_.feat_map.empty());
}

TEST_F(VioSamplingTest, RetrievalRejectsZeroDepthAndUnboundedProjections) {
  const cv::Mat image(512, 512, CV_8UC1, cv::Scalar(20));
  manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
  manager_.normal_en = true;
  const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> planes;
  for (const Vector3d position : {Vector3d(0, 0, 0), Vector3d(10, 0, 1e-9)}) {
    auto* point = new VisualPoint(position);
    auto* feature = new Feature(point, new float[64]{}, Vector2d(256, 256),
                                Vector3d::UnitZ(), Sophus::SE3(), 0);
    feature->img_ = image;
    point->AddFeatureObservation(feature);
    manager_.InsertPointIntoVoxelMap(point);
    for (const bool raycast : {false, true}) {
      manager_.ResetGrid();
      manager_.raycast_en = raycast;
      manager_.border_flag.assign(manager_.length, 0);
      manager_.rays_with_sample_points.assign(manager_.length, {});
      manager_.rays_with_sample_points[0] = {position};
      std::vector<PointWithCovariance> points;
      if (!raycast) {
        points.emplace_back();
        points.back().point_w = position;
      }
      manager_.RetrieveFromVisualSparseMap(image, points, planes);
      EXPECT_TRUE(manager_.visual_submap->voxel_points.empty());
    }
  }
}

TEST_F(VioSamplingTest, BehindCameraPointPreservesObservationHistory) {
  const cv::Mat image(512, 512, CV_8UC1, cv::Scalar(20));
  manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
  point_.pos_ = Vector3d(0, 0, -1);
  auto* feature = new Feature(
      &point_, new float[64]{}, Vector2d(256, 256), Vector3d::UnitZ(),
      Sophus::SE3(Matrix3d::Identity(), Vector3d::UnitX()), 0);
  point_.AddFeatureObservation(feature);
  point_.ref_patch = feature;
  point_.has_ref_patch_ = true;
  manager_.UpdateVisualMapPoints(image);
  EXPECT_EQ(point_.obs_.size(), 1u);
  EXPECT_EQ(point_.ref_patch, feature);
  EXPECT_EQ(manager_.update_flag[0], 0);
}

TEST_F(VioSamplingTest, InvalidReplacementPreservesFullObservationHistory) {
  const cv::Mat image(512, 512, CV_8UC1, cv::Scalar(20));
  manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
  point_.pos_ = Vector3d(-1.27, 0, 1);  // Projects to column 2: no full patch.
  for (int i = 0; i < 30; ++i) {
    auto* feature = new Feature(
        &point_, new float[64]{}, Vector2d(256, 256), Vector3d::UnitZ(),
        Sophus::SE3(Matrix3d::Identity(), Vector3d::UnitX()), 0);
    feature->score_ = i;
    point_.AddFeatureObservation(feature);
  }
  const auto history = point_.obs_;
  point_.ref_patch = point_.obs_.back();
  point_.has_ref_patch_ = true;
  manager_.UpdateVisualMapPoints(image);
  EXPECT_EQ(point_.obs_, history);
  EXPECT_EQ(point_.ref_patch, history.back());
  EXPECT_EQ(manager_.update_flag[0], 0);
}

TEST_F(VioSamplingTest, GradientSamplingUsesImageStride) {
  cv::Mat storage(512, 534, CV_8UC1);
  for (int row = 0; row < storage.rows; ++row) {
    for (int col = 0; col < storage.cols; ++col) {
      storage.at<std::uint8_t>(row, col) = (row * 7 + col * 13) % 251;
    }
  }
  const cv::Mat image = storage(cv::Rect(8, 0, 512, 512));
  point_.pos_ = Vector3d(0.00125, 0.0025, 1);
  Feature reference(&point_, new float[64]{}, Vector2d(256.25, 256.5),
                    Vector3d::UnitZ(), Sophus::SE3(), 0);
  point_.ref_patch = &reference;
  reference.img_ = image;
  manager_.PrecomputeReferencePatches(1);
  const Eigen::MatrixXd strided_jacobian = manager_.H_sub_inv;
  reference.img_ = image.clone();
  manager_.PrecomputeReferencePatches(1);
  EXPECT_TRUE(strided_jacobian.isApprox(manager_.H_sub_inv, 1e-12));

  manager_.visual_submap->search_levels = {0};
  manager_.UpdateState(image, 1);
  const FilterState strided_state = state_;
  state_ = prior_;
  manager_.UpdateState(image.clone(), 1);
  EXPECT_TRUE(strided_state.rot_end.isApprox(state_.rot_end, 1e-12));
  EXPECT_TRUE(strided_state.pos_end.isApprox(state_.pos_end, 1e-12));
}

TEST_F(VioSamplingTest, ReselectsReferenceAfterRemoval) {
  const cv::Mat image(512, 512, CV_8UC1, cv::Scalar(20));
  manager_.outlier_threshold = 1000;
  manager_.new_frame_ = std::make_unique<Frame>(&camera_, image);
  auto* point = new VisualPoint(Vector3d(0, 0, 1));
  point->normal_ = Vector3d::UnitZ();
  point->is_normal_initialized_ = true;
  auto* first = new Feature(point, new float[64]{}, Vector2d(256, 256),
                            Vector3d::UnitZ(), Sophus::SE3(), 0);
  first->img_ = image;
  first->inv_expo_time_ = 1;
  first->frame_id = 1;
  point->AddFeatureObservation(first);
  point->ref_patch = first;
  point->has_ref_patch_ = true;
  point->RemoveFeatureObservation(first);
  ASSERT_EQ(point->ref_patch, nullptr);
  auto* second = new Feature(point, new float[64]{}, Vector2d(256, 256),
                             Vector3d::UnitZ(), Sophus::SE3(), 0);
  second->img_ = image;
  second->inv_expo_time_ = 1;
  second->frame_id = 2;
  point->AddFeatureObservation(second);
  manager_.InsertPointIntoVoxelMap(point);
  std::vector<PointWithCovariance> points(1);
  points.front().point_w = point->pos_;
  for (bool normal : {false, true}) {
    for (bool inverse : {false, true}) {
      manager_.normal_en = normal;
      manager_.inverse_composition_en = inverse;
      manager_.ResetGrid();
      manager_.RetrieveFromVisualSparseMap(image, points, {});
      ASSERT_EQ(manager_.total_points, 1);
      EXPECT_EQ(point->ref_patch, second);
      manager_.ComputeJacobianAndUpdateEkf(image);
      EXPECT_TRUE(state_.cov.allFinite());
      EXPECT_TRUE(state_.rot_end.allFinite());
    }
  }
}

TEST(VioWarpPatchTest, SamplesStridedImageAndClipsAtCoarseLevel) {
  cv::Mat storage(10, 13, CV_8UC1);
  for (int row = 0; row < storage.rows; ++row) {
    for (int col = 0; col < storage.cols; ++col) {
      storage.at<std::uint8_t>(row, col) = 4 * row + 8 * col;
    }
  }
  const cv::Mat image = storage(cv::Rect(3, 2, 6, 6));
  ASSERT_FALSE(image.isContinuous());
  VIOManager manager(1);
  manager.patch_size_total = 4;
  std::array<float, 8> patch;
  patch.fill(-1);

  manager.WarpPatch(Eigen::Matrix2d::Identity(), image, Vector2d(1.25, 1.5),
                    0, 0, 1, 1, patch.data());

  // Only (1.25, 1.5) is inside the ROI. Its intensity is 32 + 8u + 4v.
  const std::array<float, 8> expected = {-1, -1, -1, -1, 0, 0, 0, 48};
  EXPECT_EQ(patch, expected);
}

TEST(VioWarpPatchTest, PreservesClippedPixelsBeforeAnInvalidCoordinate) {
  const cv::Mat image(12, 12, CV_8UC1, cv::Scalar(20));
  Eigen::Matrix2d warp;
  warp << 1, -1, -1, 1;
  VIOManager manager(1);
  manager.patch_size_total = 16;
  std::array<float, 16> patch;
  patch.fill(-1);

  // The singular inverse clips the first two samples, then multiplies
  // infinity by zero at x=0 in patch coordinates.
  EXPECT_THROW(manager.WarpPatch(warp, image, Vector2d(3.5, 3.5), 0, 0, 0, 2,
                                 patch.data()),
               std::out_of_range);
  const std::array<float, 16> expected = {0,  0,  -1, -1, -1, -1, -1, -1,
                                          -1, -1, -1, -1, -1, -1, -1, -1};
  EXPECT_EQ(patch, expected);
}

TEST(VioSamplingConfigTest, RejectsNonPositiveAndOddPatchSizes) {
  livo_atlas::PinholeCamera camera(
      {"Pinhole", 512, 512, 1, 200, 200, 256, 256, {}});
  for (int patch_size : {-2, 0, 1, 7, 9}) {
    SCOPED_TRACE(patch_size);
    VIOManager manager;
    manager.cam = &camera;
    manager.grid_size = 32;
    manager.raycast_en = false;
    manager.patch_size = patch_size;
    manager.patch_pyramid_level = 4;
    manager.lidar_from_imu_rotation_ = Matrix3d::Identity();
    manager.Rcl = Matrix3d::Identity();
    manager.lidar_from_imu_translation_ = Vector3d::Zero();
    manager.Pcl = Vector3d::Zero();
    EXPECT_THROW(manager.InitializeVio(), std::invalid_argument);
    EXPECT_EQ(manager.visual_submap, nullptr);
  }
}

}  // namespace
}  // namespace livo_atlas
