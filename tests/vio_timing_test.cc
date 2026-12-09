#include "livo_atlas/frontend/vision/vio.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "livo_atlas/camera/pinhole_camera.h"
#include "test_images.h"

namespace livo_atlas {
namespace {

struct VisualScene {
  explicit VisualScene(bool inverse_composition = false, int threads = 1)
      : manager(threads) {
    manager.cam = &camera;
    manager.state = &state;
    manager.state_propagat = &prior;
    manager.grid_size = 32;
    manager.patch_size = 8;
    manager.patch_pyramid_level = 3;
    manager.max_iterations = 3;
    manager.img_point_cov = 100;
    manager.outlier_threshold = 1000;
    manager.normal_en = true;
    manager.raycast_en = false;
    manager.exposure_estimate_en = true;
    manager.inverse_composition_en = inverse_composition;
    manager.plot_flag = false;
    manager.SetImuFromLidarExtrinsic(Vector3d::Zero(), Matrix3d::Identity());
    manager.SetLidarToCameraExtrinsic(RigidTransform{});
    manager.InitializeVio();
    for (int y = 0; y < 12; ++y) {
      for (int x = 0; x < 12; ++x) {
        PointWithCovariance point;
        point.point_w = Vector3d((x - 5.5) * 0.3, (y - 5.5) * 0.3, 4);
        point.normal = Vector3d::UnitZ();
        point.var = Matrix3d::Identity() * 0.001;
        points.push_back(point);
      }
    }
  }

  PinholeCamera camera{{"Pinhole", 512, 512, 1, 200, 200, 256, 256, {}}};
  FilterState state;
  FilterState prior;
  std::vector<PointWithCovariance> points;
  const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> planes;
  VIOManager manager;
};

void ExpectSameState(const FilterState& actual, const FilterState& expected) {
  EXPECT_TRUE(actual.rot_end.isApprox(expected.rot_end, 0));
  EXPECT_TRUE(actual.pos_end.isApprox(expected.pos_end, 0));
  EXPECT_TRUE(actual.vel_end.isApprox(expected.vel_end, 0));
  EXPECT_DOUBLE_EQ(actual.inv_expo_time, expected.inv_expo_time);
  EXPECT_TRUE(actual.bias_g.isApprox(expected.bias_g, 0));
  EXPECT_TRUE(actual.bias_a.isApprox(expected.bias_a, 0));
  EXPECT_TRUE(actual.gravity.isApprox(expected.gravity, 0));
  EXPECT_TRUE(actual.cov.isApprox(expected.cov, 0));
}

void ExpectSameImage(const cv::Mat& actual, const cv::Mat& expected) {
  ASSERT_EQ(actual.size(), expected.size());
  ASSERT_EQ(actual.type(), expected.type());
  if (!actual.empty()) EXPECT_EQ(cv::norm(actual, expected, cv::NORM_INF), 0);
}

void ExpectSameVisualMap(const VIOManager& actual, const VIOManager& expected) {
  ASSERT_EQ(actual.feat_map.size(), expected.feat_map.size());
  for (const auto& [location, voxel] : actual.feat_map) {
    const auto found = expected.feat_map.find(location);
    ASSERT_NE(found, expected.feat_map.end());
    const auto& expected_points = found->second->voxel_points;
    ASSERT_EQ(voxel->voxel_points.size(), expected_points.size());
    for (std::size_t i = 0; i < expected_points.size(); ++i) {
      const auto& point = *voxel->voxel_points[i];
      const auto& expected_point = *expected_points[i];
      EXPECT_TRUE(point.pos_.isApprox(expected_point.pos_, 0));
      EXPECT_TRUE(point.normal_.isApprox(expected_point.normal_, 0));
      EXPECT_TRUE(point.covariance_.isApprox(expected_point.covariance_, 0));
      EXPECT_EQ(point.is_converged_, expected_point.is_converged_);
      EXPECT_EQ(point.has_ref_patch_, expected_point.has_ref_patch_);
      ASSERT_EQ(point.obs_.size(), expected_point.obs_.size());
      auto expected_observation = expected_point.obs_.begin();
      for (const Feature* observation : point.obs_) {
        const Feature* reference = *expected_observation++;
        EXPECT_TRUE(observation->px_.isApprox(reference->px_, 0));
        EXPECT_TRUE(observation->T_f_w_.matrix().isApprox(
            reference->T_f_w_.matrix(), 0));
        EXPECT_DOUBLE_EQ(observation->inv_expo_time_, reference->inv_expo_time_);
        EXPECT_EQ(observation->level_, reference->level_);
        EXPECT_FLOAT_EQ(observation->mean_, reference->mean_);
        EXPECT_FLOAT_EQ(observation->score_, reference->score_);
        for (int pixel = 0; pixel < actual.patch_size_total; ++pixel) {
          EXPECT_FLOAT_EQ(observation->patch_[pixel], reference->patch_[pixel]);
        }
      }
    }
  }
}

VioTiming UnsetTiming() {
  const double unset = std::numeric_limits<double>::quiet_NaN();
  return {unset, unset, unset, unset, unset, unset};
}

void ExpectFrameTiming(const VioTiming& timing) {
  // IMU processing belongs to Frontend; ProcessFrame resets its field too.
  EXPECT_DOUBLE_EQ(timing.imu_seconds, 0);
  for (const double seconds : {timing.image_preparation_seconds,
                               timing.map_retrieval_seconds,
                               timing.state_estimation_seconds,
                               timing.map_update_seconds,
                               timing.visualization_seconds}) {
    EXPECT_TRUE(std::isfinite(seconds));
    EXPECT_GE(seconds, 0);
  }
  EXPECT_GT(timing.image_preparation_seconds, 0);
}

class VioTimingTest : public ::testing::TestWithParam<bool> {};

TEST_P(VioTimingTest, TrackedFramesPreserveStateImagesAndVisualMap) {
  // Compare both timing overloads and OpenMP team sizes on identical frames.
  VisualScene timed(GetParam(), 2);
  VisualScene legacy(GetParam());
  VioTiming timing = UnsetTiming();
  for (int frame = 0; frame < 3; ++frame) {
    SCOPED_TRACE(frame);
    cv::Mat timed_image = test_data::MakeImage(512, 512, 3);
    timed_image += cv::Scalar::all(frame * 2);
    cv::Mat legacy_image = timed_image.clone();
    timed.prior = timed.state;
    legacy.prior = legacy.state;
    timed.manager.plot_flag = legacy.manager.plot_flag = frame == 2;
    timed.manager.ProcessFrame(timed_image, timed.points, timed.planes, frame,
                               &timing);
    legacy.manager.ProcessFrame(legacy_image, legacy.points, legacy.planes,
                                frame);

    ExpectFrameTiming(timing);
    ExpectSameState(timed.state, legacy.state);
    ExpectSameImage(timed_image, legacy_image);
    ExpectSameImage(timed.manager.img_rgb, legacy.manager.img_rgb);
    ExpectSameImage(timed.manager.img_cp, legacy.manager.img_cp);
    EXPECT_TRUE(timed.manager.new_frame_->T_f_w_.matrix().isApprox(
        legacy.manager.new_frame_->T_f_w_.matrix(), 0));
    EXPECT_EQ(timed.manager.total_points, legacy.manager.total_points);
    EXPECT_EQ(timed.manager.visual_submap->errors,
              legacy.manager.visual_submap->errors);
    EXPECT_EQ(timed.manager.visual_submap->propa_errors,
              legacy.manager.visual_submap->propa_errors);
    EXPECT_EQ(timed.manager.visual_submap->search_levels,
              legacy.manager.visual_submap->search_levels);
    EXPECT_EQ(timed.manager.visual_submap->warp_patch,
              legacy.manager.visual_submap->warp_patch);
    EXPECT_EQ(timed.manager.visual_submap->inv_expo_list,
              legacy.manager.visual_submap->inv_expo_list);
    ExpectSameVisualMap(timed.manager, legacy.manager);
    ASSERT_EQ(timed.manager.debug_images_.size(),
              legacy.manager.debug_images_.size());
    for (std::size_t i = 0; i < timed.manager.debug_images_.size(); ++i) {
      const auto& actual = timed.manager.debug_images_[i];
      const auto& expected = legacy.manager.debug_images_[i];
      // Names can include both current and reference global Frame IDs.
      EXPECT_EQ(actual.name.substr(actual.name.rfind('_')),
                expected.name.substr(expected.name.rfind('_')));
      ExpectSameImage(actual.image, expected.image);
    }
    ASSERT_FALSE(timed.manager.feat_map.empty());
    if (frame > 0) {
      ASSERT_GT(timed.manager.total_points, 0);
      EXPECT_FALSE(timed.state.cov.isApprox(FilterState().cov, 0));
      EXPECT_GT(cv::norm(timed.manager.img_rgb, timed.manager.img_cp,
                         cv::NORM_INF),
                0);
    }
    if (frame == 2) EXPECT_GT(timed.manager.debug_images_.size(), 3);
  }
}

INSTANTIATE_TEST_SUITE_P(CompositionModes, VioTimingTest,
                         ::testing::Values(false, true));

TEST(VioFrameTimingTest, EmptyInputResetsTimingAndPreservesState) {
  VisualScene scene;
  scene.points.clear();
  scene.manager.plot_flag = true;
  const FilterState initial = scene.state;
  VioTiming timing = UnsetTiming();
  auto image = test_data::MakeImage(512, 512, 1);

  scene.manager.ProcessFrame(image, scene.points, scene.planes, 0, &timing);

  ExpectFrameTiming(timing);
  ExpectSameState(scene.state, initial);
  EXPECT_EQ(scene.manager.total_points, 0);
  EXPECT_TRUE(scene.manager.feat_map.empty());
  EXPECT_TRUE(scene.manager.debug_images_.empty());
}

TEST(VioFrameTimingTest, ReusedTimingHandlesNonemptyMapWithNoMatches) {
  VisualScene scene;
  VioTiming timing;
  auto image = test_data::MakeImage(512, 512, 3);
  scene.manager.ProcessFrame(image, scene.points, scene.planes, 0, &timing);
  ASSERT_FALSE(scene.manager.feat_map.empty());
  const auto voxel_count = scene.manager.feat_map.size();
  scene.state.pos_end.x() = 100;
  scene.prior = scene.state;
  const FilterState before = scene.state;
  scene.manager.plot_flag = true;
  timing = UnsetTiming();
  image = test_data::MakeImage(512, 512, 3);

  scene.manager.ProcessFrame(image, scene.points, scene.planes, 1, &timing);

  ExpectFrameTiming(timing);
  ExpectSameState(scene.state, before);
  EXPECT_EQ(scene.manager.total_points, 0);
  EXPECT_TRUE(scene.manager.visual_submap->voxel_points.empty());
  EXPECT_EQ(scene.manager.feat_map.size(), voxel_count);
  EXPECT_TRUE(scene.manager.debug_images_.empty());
}

}  // namespace
}  // namespace livo_atlas
