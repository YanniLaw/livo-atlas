#include <gtest/gtest.h>
#include <sophus/se3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <unordered_map>

#include "livo_atlas/camera/pinhole_camera.h"
#include "livo_atlas/frontend/vision/feature.h"
#include "livo_atlas/frontend/vision/vio.h"

namespace livo_atlas {
namespace {

class VioReferencePatchTest : public ::testing::Test {
 protected:
  void SetUp() override {
    manager_.visual_submap = new SubSparseMap;
    manager_.total_points = 1;
    manager_.patch_size_total = 4;
    manager_.update_flag = {1};
    manager_.visual_submap->voxel_points.push_back(&point_);
    point_.normal_ = Vector3d(0, 0, 1);
    point_.is_normal_initialized_ = true;
  }

  void AddObservations(bool cached) {
    for (int index = 0; index < 6; ++index) {
      const float mean = 10 * (index + 1);
      auto* feature =
          new Feature(&point_, new float[4]{mean, mean + 2, mean, mean - 2},
                      Vector2d::Zero(), Vector3d(0, 0, 1), Sophus::SE3(), 0);
      feature->frame_id = index;
      feature->mean_ = cached ? mean : 0;
      point_.obs_.push_back(feature);
    }
  }

  void ExpectCenteredScores() {
    // All patches share centered values (0, 2, 0, -2): NCC = 1.
    // Identity poses and the frontal normal add a view score of 1.
    ASSERT_TRUE(point_.has_ref_patch_);
    for (const Feature* feature : point_.obs_) {
      EXPECT_FLOAT_EQ(feature->score_, 2) << "feature " << feature->frame_id;
      EXPECT_FLOAT_EQ(feature->mean_, 10 * (feature->frame_id + 1));
    }
  }

  VisualPoint point_{Vector3d(0, 0, 1)};
  VIOManager manager_{2, 1.0};
  const std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> plane_map_;
};

TEST_F(VioReferencePatchTest, CorrelationsAreIndependentOfObservationOrder) {
  const std::array<std::array<float, 4>, 6> patches = {{{1, -1, 0, 0},
                                                        {1, 1, -1, -1},
                                                        {0, 1, -1, 0},
                                                        {2, -1, -1, 0},
                                                        {-1, 0, 0, 1},
                                                        {0, 0, 1, -1}}};
  for (int i = 0; i < 6; ++i) {
    auto* patch = new float[4];
    for (int j = 0; j < 4; ++j) patch[j] = patches[i][j] + 10 * i;
    auto* feature = new Feature(&point_, patch, Vector2d::Zero(),
                                Vector3d::UnitZ(), Sophus::SE3(), 0);
    feature->frame_id = i;
    feature->mean_ = 0;
    point_.obs_.push_back(feature);
  }
  for (int pass = 0; pass < 2; ++pass) {
    manager_.UpdateReferencePatches(plane_map_);
    for (const Feature* feature : point_.obs_) {
      const auto& candidate = patches[feature->frame_id];
      double sum = 0;
      for (int i = 0; i < 6; ++i) {
        if (i == feature->frame_id) continue;
        double dot = 0, first_energy = 0, second_energy = 0;
        for (int j = 0; j < 4; ++j) {
          dot += candidate[j] * patches[i][j];
          first_energy += candidate[j] * candidate[j];
          second_energy += patches[i][j] * patches[i][j];
        }
        sum += std::abs(dot / std::sqrt(first_energy * second_energy));
      }
      EXPECT_NEAR(feature->score_, 1 + sum / 5, 1e-6);
    }
    point_.obs_.reverse();
  }
}

TEST_F(VioReferencePatchTest, ConstantPatchesDoNotBecomeReferences) {
  for (int i = 0; i < 6; ++i) {
    auto* feature =
        new Feature(&point_, new float[4]{10, 10, 10, 10}, Vector2d::Zero(),
                    Vector3d::UnitZ(), Sophus::SE3(), 0);
    feature->frame_id = i;
    point_.obs_.push_back(feature);
  }
  manager_.UpdateReferencePatches(plane_map_);
  EXPECT_FALSE(point_.has_ref_patch_);
  EXPECT_EQ(point_.ref_patch, nullptr);
  for (const Feature* feature : point_.obs_)
    EXPECT_TRUE(std::isfinite(feature->score_));
}

TEST_F(VioReferencePatchTest, ConstantComparisonsAreExcludedFromMeanScore) {
  AddObservations(false);
  auto it = point_.obs_.begin();
  for (int i = 0; i < 3; ++i, ++it) {
    std::fill((*it)->patch_, (*it)->patch_ + 4, 10);
  }
  manager_.UpdateReferencePatches(plane_map_);
  ASSERT_TRUE(point_.has_ref_patch_);
  EXPECT_GE(point_.ref_patch->frame_id, 3);
  for (const Feature* feature : point_.obs_) {
    EXPECT_TRUE(std::isfinite(feature->score_));
    if (feature->frame_id >= 3) EXPECT_NEAR(feature->score_, 2, 1e-6);
  }
}

TEST_F(VioReferencePatchTest, UsesCachedPatchMeans) {
  AddObservations(true);
  manager_.UpdateReferencePatches(plane_map_);
  ExpectCenteredScores();
}

TEST_F(VioReferencePatchTest, ScoresStayEqualAfterMeansAreCached) {
  AddObservations(false);
  manager_.UpdateReferencePatches(plane_map_);
  ExpectCenteredScores();
  manager_.UpdateReferencePatches(plane_map_);
  ExpectCenteredScores();
}

TEST_F(VioReferencePatchTest, NormalRefinementUsesLidarVoxelResolution) {
  AddObservations(false);
  point_.pos_ = Vector3d(1.25, .25, 5.25);
  point_.previous_normal_ = Vector3d::UnitY();
  point_.covariance_ = Matrix3d::Identity() * .001;
  int next_plane_id = 0;
  VoxelOctreeNode node(0, 0, 3, 100, .01, next_plane_id);
  node.plane_ptr_->is_plane_ = true;
  node.plane_ptr_->normal_ = Vector3d::UnitY();
  node.plane_ptr_->center_ = point_.pos_;
  node.plane_ptr_->d_ = -.25;
  node.plane_ptr_->radius_ = 1;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> planes;
  planes[VoxelKey(point_.pos_, 1.0)] = &node;
  manager_.UpdateReferencePatches(planes);
  EXPECT_TRUE(point_.normal_.isApprox(Vector3d::UnitY(), 0));
}

TEST(VioVoxelLookupTest, RaycastUsesLidarVoxelResolution) {
  PinholeCamera camera({"Pinhole", 512, 512, 1, 200, 200, 256, 256, {}});
  VIOManager manager(2, 1.0);
  manager.cam = &camera;
  manager.grid_size = 32;
  manager.patch_size = 8;
  manager.patch_pyramid_level = 1;
  manager.raycast_en = false;
  manager.normal_en = true;
  manager.SetImuFromLidarExtrinsic(Vector3d::Zero(), Matrix3d::Identity());
  manager.SetLidarToCameraExtrinsic(RigidTransform{});
  manager.InitializeVio();
  const cv::Mat image(512, 512, CV_8UC1, cv::Scalar(20));
  manager.new_frame_ = std::make_unique<Frame>(&camera, image);
  manager.ResetGrid();
  manager.InsertPointIntoVoxelMap(new VisualPoint(Vector3d(100, 100, 100)));
  manager.raycast_en = true;
  manager.border_flag.assign(manager.length, 0);
  manager.rays_with_sample_points.resize(manager.length);
  const Vector3d sample(1.25, .25, 5.25);
  manager.rays_with_sample_points[0] = {sample};
  int next_plane_id = 0;
  VoxelOctreeNode node(0, 0, 3, 100, .01, next_plane_id);
  node.plane_ptr_->is_plane_ = true;
  node.plane_ptr_->center_ = sample;
  node.plane_ptr_->normal_ = Vector3d::UnitZ();
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> planes;
  planes[VoxelKey(sample, 1.0)] = &node;
  std::vector<PointWithCovariance> points;
  manager.RetrieveFromVisualSparseMap(image, points, planes);
  ASSERT_EQ(manager.visual_submap->add_from_voxel_map.size(), 1u);
  EXPECT_TRUE(
      manager.visual_submap->add_from_voxel_map[0].point_w.isApprox(sample, 0));
}

}  // namespace
}  // namespace livo_atlas
