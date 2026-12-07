#include "livo_atlas/core/map_view.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <vector>

#include "core/fixtures.h"
#include "livo_atlas/io/keyframe_store.h"
#include "livo_atlas/io/loop_closure_store.h"
#include "livo_atlas/io/online_submap_store.h"
#include "livo_atlas/mapping/keyframe.h"
#include "livo_atlas/mapping/online_submap.h"
#include "livo_atlas/mapping/pose_snapshot.h"
#include "mapping/keyframe_fixtures.h"

namespace livo_atlas {
namespace {

namespace fs = std::filesystem;

class MapViewTest : public testing::Test {
 protected:
  void SetUp() override {
    frames_ = std::make_unique<KeyframeStore>(dataset_,
                                              options_.frontend.calibration);
  }

  void TearDown() override { fs::remove_all(options_.exporter.directory); }

  void AddFrames(std::uint64_t count) {
    const auto result = test_data::KeyframeResult(UpdateKind::kLidarOnly);
    for (auto id = frames_->ids().size(); id < count; ++id) {
      auto frame = CaptureKeyframe(id, result);
      frame.timestamp += id * 0.01;
      frame.odom_from_body = {};
      frame.odom_from_body.translation.x() = id * 0.01;
      frames_->Append(frame);
    }
  }

  void IndexFrames(std::uint64_t count, int max_keyframes,
                   bool seal_tail = true) {
    const OnlineSubmapOptions options;
    submaps_ = std::make_unique<OnlineSubmapStore>(
        dataset_ / "online_submaps", *frames_, max_keyframes, options);
    OnlineSubmapBuilder builder(max_keyframes, options);
    for (std::uint64_t id = 0; id < count; ++id) {
      for (const auto& revision : builder.AddKeyframe(
               id, frames_->ReadTimestamp(id), frames_->ReadRawBodyPose(id))) {
        submaps_->AppendRevision(revision);
      }
    }
    if (seal_tail) {
      for (const auto& revision : builder.Finish()) {
        submaps_->AppendRevision(revision);
      }
    }
  }

  const SystemOptions options_ = test::Options(FrontendMode::kLidarOnly);
  const fs::path dataset_ = options_.exporter.directory / "keyframes";
  std::unique_ptr<KeyframeStore> frames_;
  std::unique_ptr<OnlineSubmapStore> submaps_;
};

TEST_F(MapViewTest, OpensLatestSealedMap) {
  AddFrames(4);
  IndexFrames(4, 2);
  std::vector<RigidTransform> raw;
  PoseUpdate update;
  for (const auto id : frames_->ids()) {
    raw.push_back(frames_->ReadRawBodyPose(id));
    auto pose = raw.back();
    pose.translation.x() += 10.;
    update.poses.push_back({id, pose});
  }
  update.optimized_frame_count = update.poses.size();
  const auto first = MakePoseSnapshot(update, {}, raw);
  submaps_->WritePoseSnapshot(first);
  update.base_version = first.version;
  for (auto& pose : update.poses) {
    pose.map_from_body.translation.x() += 5.;
  }
  submaps_->WritePoseSnapshot(MakePoseSnapshot(update, first, raw));

  const auto view = OpenMap(dataset_);
  EXPECT_EQ(view->poses->version, 2u);
  EXPECT_EQ(view->poses->parent_frame, PoseFrame::kMap);
  EXPECT_EQ(view->poses->frame_count, 4u);
  EXPECT_EQ(view->keyframes.frame_count(), 4u);
  ASSERT_EQ(view->submaps.size(), 2u);
  EXPECT_EQ(view->submaps[1].state, OnlineSubmapState::kSealed);
  EXPECT_EQ(view->calibration.camera.width,
            frames_->calibration().camera.width);

  MapReader reader(view, {});
  const auto submap = reader.ReadSubmap(1);
  EXPECT_EQ(submap.membership.primary.anchor_keyframe_id, 2u);
  EXPECT_DOUBLE_EQ(submap.parent_from_submap.translation.x(), 15.02);
  EXPECT_EQ(submap.pose_version, 2u);
  EXPECT_THROW(reader.ReadSubmap(2), std::out_of_range);
}

TEST_F(MapViewTest, OpensEmptySealedMap) {
  IndexFrames(0, 2);
  const auto view = OpenMap(dataset_);
  EXPECT_EQ(view->poses->version, 0u);
  EXPECT_EQ(view->poses->parent_frame, PoseFrame::kOdom);
  EXPECT_EQ(view->poses->frame_count, 0u);
  EXPECT_TRUE(view->submaps.empty());
  EXPECT_NO_THROW(MapReader(view, {}));
}

TEST_F(MapViewTest, RejectsUnsealedOrUnindexedArchive) {
  AddFrames(1);
  IndexFrames(1, 2, /*seal_tail=*/false);
  EXPECT_THROW(OpenMap(dataset_), std::invalid_argument);

  auto sealed = submaps_->Read(0);
  sealed.state = OnlineSubmapState::kSealed;
  ++sealed.membership_revision;
  submaps_->AppendRevision(sealed);
  AddFrames(2);
  EXPECT_THROW(OpenMap(dataset_), std::invalid_argument);
}

TEST_F(MapViewTest, RejectsIncompleteLoopArchive) {
  AddFrames(1);
  IndexFrames(1, 2);
  const LoopClosureStore loop(frames_->CaptureReadView(), {});
  ASSERT_EQ(InspectLoopDataset(dataset_).status,
            LoopRecoveryStatus::kIncomplete);
  EXPECT_THROW(OpenMap(dataset_), std::invalid_argument);
}

TEST_F(MapViewTest, RejectsMixedPrefixes) {
  AddFrames(4);
  IndexFrames(4, 2);
  const auto view = OpenMap(dataset_);

  auto shortened = std::make_shared<PoseSnapshot>(*view->poses);
  shortened->poses.pop_back();
  --shortened->frame_count;
  auto wrong_poses = std::make_shared<MapView>(*view);
  wrong_poses->poses = shortened;
  EXPECT_THROW(MapReader(wrong_poses, {}), std::invalid_argument);

  auto missing_members = std::make_shared<MapView>(*view);
  missing_members->submaps.pop_back();
  EXPECT_THROW(MapReader(missing_members, {}), std::invalid_argument);
}

TEST_F(MapViewTest, ReadsOnlyRequestedSubmap) {
  AddFrames(4);
  IndexFrames(4, 2);
  ASSERT_TRUE(fs::remove(dataset_ / "frames/2/cloud.pcd"));

  MapReader reader(OpenMap(dataset_), {});
  EXPECT_EQ(reader.ReadSubmap(0).data->input_point_count, 2u);
  EXPECT_THROW(reader.ReadSubmap(1), std::runtime_error);
  EXPECT_EQ(reader.ReadSubmap(0).data->input_point_count, 2u);
}

TEST_F(MapViewTest, OversizedMembershipCanBeListed) {
  AddFrames(65);
  IndexFrames(65, 65);
  const auto view = OpenMap(dataset_);
  ASSERT_EQ(view->submaps.size(), 1u);
  EXPECT_EQ(view->submaps[0].primary.keyframe_ids.size(), 65u);
  EXPECT_THROW(MapReader(view, {}), std::invalid_argument);
}

}  // namespace
}  // namespace livo_atlas
