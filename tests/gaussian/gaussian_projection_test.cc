#include "livo_atlas/gaussian/gaussian_projection.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace livo_atlas {
namespace {

GaussianCamera Camera() {
  GaussianCamera camera;
  camera.width = 100;
  camera.height = 80;
  camera.K << 100, 0, 49.5, 0, 100, 39.5, 0, 0, 1;
  return camera;
}

GaussianExtent Point(double x = 0, double y = 0, double z = 4) {
  return {0, {x, y, z}, {x, y, z}, .03};
}

TEST(GaussianProjection, FloatRepresentableInputsWithOverflowAreUncertain) {
  auto camera = Camera();
  camera.K(0, 0) = 1e30;
  auto result = ProjectGaussianExtents({Point(1)}, camera, {}, 0);
  EXPECT_TRUE(result.uncertain);
  EXPECT_EQ(result.candidate_pixels, 8000u);
  camera.K(0, 0) = 1e12;
  result = ProjectGaussianExtents({Point(1e30)}, camera, {}, 0);
  EXPECT_TRUE(result.uncertain);
  EXPECT_EQ(result.candidate_pixels, 8000u);
}

TEST(GaussianProjection, OriginalPixelCentersAreConvertedExactlyOnce) {
  const auto result = ProjectGaussianExtents({Point()}, Camera(), {}, 0);
  // Radius6 plus outward FP32 padding gives [43,57) x [33,47).
  EXPECT_EQ(result.candidate_pixels, 196u);
  EXPECT_EQ(result.distance, 4);
  EXPECT_FALSE(result.uncertain);
  auto shifted = Camera();
  shifted.K(0, 2) -= .5;
  shifted.K(1, 2) -= .5;
  EXPECT_EQ(ProjectGaussianExtents({Point()}, shifted, {}, 0).candidate_pixels,
            169u);
}

TEST(GaussianProjection, OverlappingOriginsUseRectangleUnion) {
  auto second = Point(.4);
  second.origin_keyframe_id = 1;
  const auto result =
      ProjectGaussianExtents({Point(), second}, Camera(), {}, 0);
  EXPECT_EQ(result.candidate_pixels, 336u);
  EXPECT_EQ(result.distance, 4);
}

TEST(GaussianProjection, CenterDepthClippingKeepsCrossingNearPlane) {
  EXPECT_EQ(ProjectGaussianExtents({Point(0, 0, -4)}, Camera(), {}, 0)
                .candidate_pixels,
            0u);
  EXPECT_EQ(ProjectGaussianExtents({Point(0, 0, .005)}, Camera(), {}, 0)
                .candidate_pixels,
            0u);
  EXPECT_EQ(ProjectGaussianExtents({Point(0, 0, 1e11)}, Camera(), {}, 0)
                .candidate_pixels,
            0u);
  auto crossing = Point();
  crossing.min = {-1, -1, -1};
  crossing.max = {1, 1, 2};
  const auto result = ProjectGaussianExtents({crossing}, Camera(), {}, 0);
  EXPECT_EQ(result.candidate_pixels, 8000u);
  EXPECT_FALSE(result.uncertain);
  crossing.max = {1, 1, 1};
  EXPECT_EQ(
      ProjectGaussianExtents({crossing}, Camera(), {}, 0).candidate_pixels,
      8000u);
}

TEST(GaussianProjection, PixelEdgesIncludeFootprintsBeyondTheCenter) {
  EXPECT_GT(
      ProjectGaussianExtents({Point(2)}, Camera(), {}, 0).candidate_pixels, 0u);
  EXPECT_EQ(
      ProjectGaussianExtents({Point(2.4)}, Camera(), {}, 0).candidate_pixels,
      0u);
  EXPECT_EQ(
      ProjectGaussianExtents({Point(-2.4)}, Camera(), {}, 0).candidate_pixels,
      0u);
}

TEST(GaussianProjection, RotationAndMaximumAxisScaleRemainConservative) {
  RigidTransform rotated;
  rotated.rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  const auto result = ProjectGaussianExtents({Point(1)}, Camera(), rotated, 0);
  EXPECT_EQ(result.candidate_pixels, 196u);
  EXPECT_DOUBLE_EQ(result.distance, std::sqrt(17));
  auto large = Point();
  large.max_scale = .2;
  EXPECT_GT(
      ProjectGaussianExtents({large}, Camera(), rotated, 0).candidate_pixels,
      result.candidate_pixels);
}

TEST(GaussianProjection, NumericUncertaintyKeepsTheWholeCanvas) {
  auto camera = Camera();
  camera.K(0, 0) = 1e308;
  auto result = ProjectGaussianExtents({Point()}, camera, {}, 0);
  EXPECT_TRUE(result.uncertain);
  EXPECT_EQ(result.candidate_pixels, 8000u);
  result = ProjectGaussianExtents({Point(1e300)}, Camera(), {}, 0);
  EXPECT_TRUE(result.uncertain);
  EXPECT_EQ(result.candidate_pixels, 8000u);
  result = ProjectGaussianExtents({Point()}, Camera(), {},
                                  std::numeric_limits<double>::infinity());
  EXPECT_TRUE(result.uncertain);
  EXPECT_EQ(result.candidate_pixels, 8000u);
}

TEST(GaussianProjection, LargeParentCoordinatesCannotCullByCancellation) {
  const auto result = ProjectGaussianExtents({Point()}, Camera(), {}, 1e8);
  EXPECT_EQ(result.candidate_pixels, 8000u);
}

TEST(GaussianProjection, MalformedInputsFailBeforeProjection) {
  auto extent = Point();
  extent.max_scale = 0;
  EXPECT_THROW(ProjectGaussianExtents({extent}, Camera(), {}, 0),
               std::invalid_argument);
  extent = Point();
  extent.min.x() = 1;
  EXPECT_THROW(ProjectGaussianExtents({extent}, Camera(), {}, 0),
               std::invalid_argument);
  auto camera = Camera();
  camera.K(0, 0) = -1;
  EXPECT_THROW(ProjectGaussianExtents({Point()}, camera, {}, 0),
               std::invalid_argument);
  EXPECT_THROW(ProjectGaussianExtents({}, Camera(), {}, 0),
               std::invalid_argument);
  EXPECT_THROW(ProjectGaussianExtents(std::vector<GaussianExtent>(11, Point()),
                                      Camera(), {}, 0),
               std::invalid_argument);
  EXPECT_THROW(ProjectGaussianExtents({Point()}, Camera(), {}, -1),
               std::invalid_argument);
}

TEST(GaussianProjection, SharedSelectionUsesAreaDistanceIdAndHistoricalOwner) {
  std::vector<GaussianSpatialCandidate> candidates{
      {1, {Point()}, {}}, {0, {Point()}, {}}, {3, {Point(0, 0, 2)}, {}}};
  const auto selection =
      SelectGaussianSpatialNeighbor(candidates, Camera(), {}, 2);
  ASSERT_TRUE(selection.submap_id);
  EXPECT_EQ(*selection.submap_id, 0u);
  EXPECT_EQ(selection.candidate_count, 2u);
  EXPECT_GT(selection.projection.candidate_pixels, 0u);
  EXPECT_FALSE(
      SelectGaussianSpatialNeighbor(candidates, Camera(), {}, 0).submap_id);
  candidates.resize(33);
  EXPECT_THROW(SelectGaussianSpatialNeighbor(candidates, Camera(), {}, 2),
               std::invalid_argument);
}

TEST(GaussianProjection, FreeCameraRanksAllVisibleBlocksByAreaDistanceAndId) {
  auto large = Point(0, 0, 6);
  large.max_scale = .2;
  const std::vector<GaussianSpatialCandidate> candidates{
      {2, {Point(.4)}, {}},
      {1, {Point()}, {}},
      {0, {Point()}, {}},
      {3, {Point(0, 0, -4)}, {}},
      {511, {large}, {}}};
  const auto ranked = RankVisibleGaussianSubmaps(candidates, Camera(), {});
  ASSERT_EQ(ranked.size(), 4u);
  EXPECT_EQ(ranked[0].submap_id, 511u);
  EXPECT_EQ(ranked[1].submap_id, 0u);
  EXPECT_EQ(ranked[2].submap_id, 1u);
  EXPECT_EQ(ranked[3].submap_id, 2u);
  EXPECT_GT(ranked[0].projection.candidate_pixels,
            ranked[1].projection.candidate_pixels);
  EXPECT_EQ(ranked[1].projection.candidate_pixels,
            ranked[3].projection.candidate_pixels);
  EXPECT_LT(ranked[1].projection.distance, ranked[3].projection.distance);
}

TEST(GaussianProjection, FreeCameraUsesParentPoseAndAllowsAnEmptyFrustum) {
  RigidTransform parent_from_submap;
  parent_from_submap.translation.z() = 8;
  RigidTransform camera_from_parent;
  camera_from_parent.rotation << -1, 0, 0, 0, 1, 0, 0, 0, -1;
  camera_from_parent.translation.z() = 10;
  const auto ranked = RankVisibleGaussianSubmaps(
      {{0, {Point()}, {}}, {1, {Point()}, parent_from_submap}}, Camera(),
      camera_from_parent);
  ASSERT_EQ(ranked.size(), 1u);
  EXPECT_EQ(ranked[0].submap_id, 0u);
  EXPECT_DOUBLE_EQ(ranked[0].projection.distance, 6);
  EXPECT_TRUE(RankVisibleGaussianSubmaps(
                  {{1, {Point()}, parent_from_submap}}, Camera(),
                  camera_from_parent)
                  .empty());
  EXPECT_TRUE(RankVisibleGaussianSubmaps({}, Camera(), {}).empty());
}

TEST(GaussianProjection, FreeCameraRetainsConservativeTranslationBound) {
  RigidTransform parent_from_submap;
  parent_from_submap.translation.x() = 1e8;
  RigidTransform camera_from_parent;
  camera_from_parent.translation.x() = -1e8;
  const auto ranked = RankVisibleGaussianSubmaps(
      {{0, {Point()}, parent_from_submap}}, Camera(), camera_from_parent);
  ASSERT_EQ(ranked.size(), 1u);
  EXPECT_EQ(ranked[0].projection.candidate_pixels, 8000u);
}

TEST(GaussianProjection, FreeCameraRejectsMalformedProjectionRequests) {
  const auto point = Point();
  auto invalid_pose = RigidTransform{};
  invalid_pose.rotation(0, 0) = 2;
  EXPECT_THROW(RankVisibleGaussianSubmaps({}, Camera(), invalid_pose),
               std::invalid_argument);
  auto invalid_camera = Camera();
  invalid_camera.width = 0;
  EXPECT_THROW(RankVisibleGaussianSubmaps({}, invalid_camera, {}),
               std::invalid_argument);
  EXPECT_THROW(
      RankVisibleGaussianSubmaps({{0, {point}, invalid_pose}}, Camera(), {}),
      std::invalid_argument);
  EXPECT_THROW(RankVisibleGaussianSubmaps({{512, {point}, {}}}, Camera(), {}),
               std::invalid_argument);
  EXPECT_THROW(
      RankVisibleGaussianSubmaps({{0, {point}, {}}, {0, {point}, {}}}, Camera(),
                                 {}),
      std::invalid_argument);
  EXPECT_THROW(
      RankVisibleGaussianSubmaps({{0, {point, point}, {}}}, Camera(), {}),
      std::invalid_argument);
  EXPECT_THROW(
      RankVisibleGaussianSubmaps(std::vector<GaussianSpatialCandidate>(33),
                                 Camera(), {}),
      std::invalid_argument);
}

}  // namespace
}  // namespace livo_atlas
