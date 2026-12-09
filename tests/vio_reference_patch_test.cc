#include <gtest/gtest.h>
#include <sophus/se3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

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
  VIOManager manager_;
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

}  // namespace
}  // namespace livo_atlas
