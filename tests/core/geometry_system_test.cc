#include <gtest/gtest.h>

#include <exception>
#include <filesystem>
#include <stdexcept>

#include "core/system_observations.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/core/map_view.h"
#include "loop_closure/loop_dataset_fixtures.h"
#include "pose_graph/pose_graph_fixtures.h"

namespace livo_atlas {
namespace {

SystemOptions GeometryOptionsForSystem() {
  auto options = test::Options(FrontendMode::kLidarOnly);
  options.keyframes.enabled = options.submaps.enabled = true;
  options.keyframes.time_threshold = 0;
  options.submap_mode = SubmapMode::kOnline;
  options.submaps.max_keyframes = 2;
  options.geometry.enabled = true;
  return options;
}

void FeedGeometry(LivoSystem& system, int frame) {
  ASSERT_TRUE(system.AddLidar(test::Scan(100 + frame * .25)));
  system.ProcessAvailable({});
}

TEST(GeometrySystemTest, RejectsIncompatibleOptionsBeforeOutput) {
  auto options = GeometryOptionsForSystem();
  options.submap_mode = SubmapMode::kKeyframeGroups;
  EXPECT_THROW(LivoSystem{options}, std::invalid_argument);
  EXPECT_FALSE(std::filesystem::exists(options.exporter.directory));
  options.submap_mode = SubmapMode::kOnline;
  options.submaps.max_keyframes = 65;
  EXPECT_THROW(LivoSystem{options}, std::invalid_argument);
  EXPECT_FALSE(std::filesystem::exists(options.exporter.directory));
}

TEST(GeometrySystemTest, OnlineGeometryFollowsCommittedObservations) {
  auto options = GeometryOptionsForSystem();
  {
    LivoSystem system(options);
    int notifications = 0;
    system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
      if (update.keyframe) ++notifications;
    });
    for (int i = 0; i < 4; ++i) FeedGeometry(system, i);
    ASSERT_GT(notifications, 0);
    const auto first = system.GetGeometrySubmap(0);
    ASSERT_TRUE(first.data);
    EXPECT_GT(first.data->input_point_count, 0u);
    EXPECT_EQ(first.pose_version, system.GetPoseSnapshot()->version);
    EXPECT_THROW(system.GetGeometrySubmap(1000), std::out_of_range);
    system.Finish();
    EXPECT_TRUE(system.GetGeometrySubmap(0).data);
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, DeviceRestartStartsNewArchive) {
  auto options = GeometryOptionsForSystem();
  const auto root = options.exporter.directory;
  options.exporter.directory = root / "before-restart";
  {
    LivoSystem system(options);
    ASSERT_TRUE(system.Enqueue(test::Scan(100)));
    ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
    ASSERT_TRUE(system.Enqueue(test::Scan(100.25)));
    ASSERT_TRUE(system.Enqueue(test::Scan(90)));
    system.DrainSensors();
    system.Finish();
    EXPECT_EQ(system.GetSlamStatus().lidar_rollback_rejections, 1u);
  }
  const auto before = OpenMap(options.exporter.directory / "keyframes");

  options.exporter.directory = root / "after-restart";
  {
    LivoSystem system(options);
    ASSERT_TRUE(system.Enqueue(test::Scan(90)));
    ASSERT_TRUE(system.Enqueue(test::Scan(90.25)));
    system.DrainSensors();
    system.Finish();
    EXPECT_EQ(system.GetSlamStatus().lidar_rollback_rejections, 0u);
  }
  const auto after = OpenMap(options.exporter.directory / "keyframes");

  EXPECT_NE(before->keyframes.directory(), after->keyframes.directory());
  for (const auto& view : {before, after}) {
    ASSERT_EQ(view->keyframes.frame_count(), 2u);
    EXPECT_EQ(view->poses->version, 0u);
    EXPECT_EQ(view->poses->frame_count, 2u);
    ASSERT_EQ(view->poses->poses.size(), 2u);
    EXPECT_EQ(view->poses->poses.front().id, 0u);
    EXPECT_EQ(view->poses->poses.back().id, 1u);
    MapReader reader(view, options.geometry);
    const auto submap = reader.ReadSubmap(0);
    ASSERT_TRUE(submap.data);
    EXPECT_GT(submap.data->input_point_count, 0u);
  }
  EXPECT_DOUBLE_EQ(before->keyframes.ReadTimestamp(0), 100.125);
  EXPECT_DOUBLE_EQ(before->keyframes.ReadTimestamp(1), 100.375);
  EXPECT_DOUBLE_EQ(after->keyframes.ReadTimestamp(0), 90.125);
  EXPECT_DOUBLE_EQ(after->keyframes.ReadTimestamp(1), 90.375);
  std::filesystem::remove_all(root);
}

TEST(GeometrySystemTest, MapQueryFailureLeavesSystemUsable) {
  auto options = GeometryOptionsForSystem();
  {
    LivoSystem system(options);
    for (int i = 0; i < 3; ++i) FeedGeometry(system, i);
    const auto view = system.CaptureMapView();
    ASSERT_FALSE(view->submaps.empty());
    const auto& active = view->submaps.back();
    ASSERT_EQ(active.state, OnlineSubmapState::kActive);

    auto limited_geometry = options.geometry;
    limited_geometry.max_points_per_keyframe = 1;
    MapReader reader(view, limited_geometry);
    EXPECT_THROW(reader.ReadSubmap(0), std::runtime_error);

    FeedGeometry(system, 3);
    const auto next = system.CaptureMapView();
    EXPECT_EQ(next->keyframes.frame_count(), view->keyframes.frame_count() + 1);
    EXPECT_EQ(next->poses->version, view->poses->version);
    const auto& sealed = next->submaps.at(active.primary.id);
    EXPECT_EQ(sealed.state, OnlineSubmapState::kSealed);
    EXPECT_GT(sealed.membership_revision, active.membership_revision);
    system.Finish();
    EXPECT_EQ(system.CaptureMapView()->poses->frame_count,
              next->poses->frame_count);
    EXPECT_TRUE(system.IsFinished());
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, CaptureMapViewWithoutGeometry) {
  auto options = GeometryOptionsForSystem();
  options.geometry.enabled = false;
  {
    LivoSystem system(options);
    const auto empty = system.CaptureMapView();
    EXPECT_EQ(empty->poses->version, 0u);
    EXPECT_EQ(empty->poses->frame_count, 0u);
    EXPECT_TRUE(empty->submaps.empty());

    for (int i = 0; i < 4; ++i) FeedGeometry(system, i);
    const auto view = system.CaptureMapView();
    ASSERT_EQ(view->poses->frame_count, 4u);
    EXPECT_EQ(view->keyframes.frame_count(), 4u);
    EXPECT_THROW(system.GetGeometrySubmap(0), std::logic_error);
    MapReader reader(view, {});
    const auto submap = reader.ReadSubmap(0);
    EXPECT_EQ(submap.membership.primary.keyframe_ids,
              view->submaps.front().primary.keyframe_ids);
    ASSERT_TRUE(submap.data);
    EXPECT_GT(submap.data->input_point_count, 0u);
    system.Finish();
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, ListsLargeOnlineSubmapWithoutGeometry) {
  auto options = GeometryOptionsForSystem();
  options.geometry.enabled = false;
  options.submaps.max_keyframes = 65;
  options.online_submaps.translation_threshold = 10;
  options.online_submaps.rotation_threshold_deg = 90;
  options.online_submaps.time_threshold = 100;
  {
    LivoSystem system(options);
    const auto cloud = loop_test::DenseCloud();
    for (int id = 0; id < 65; ++id) {
      PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud));
    }
    system.Finish();
    const auto view = system.CaptureMapView();
    ASSERT_EQ(view->submaps.size(), 1u);
    EXPECT_EQ(view->submaps.front().primary.keyframe_ids.size(), 65u);
    EXPECT_THROW((MapReader(view, {})), std::invalid_argument);
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, CaptureReportsInputFailure) {
  const auto options = GeometryOptionsForSystem();
  {
    LivoSystem system(options);
    FeedGeometry(system, 0);
    system.FailInput(
        std::make_exception_ptr(std::runtime_error("Input failed")));
    const auto status = system.GetSlamStatus();
    EXPECT_TRUE(status.failed);
    EXPECT_EQ(status.loop_state, LoopState::kFailed);
    EXPECT_THROW(system.CaptureMapView(), std::runtime_error);
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, GeometryQueryFailureLeavesSessionUsable) {
  auto options = GeometryOptionsForSystem();
  options.geometry.max_voxels_per_submap = 1;
  {
    LivoSystem system(options);
    FeedGeometry(system, 0);
    const auto stats = system.GetGeometryStats();
    EXPECT_EQ(stats.cloud_reads, 0u);
    EXPECT_EQ(stats.full_builds, 0u);
    EXPECT_THROW(system.GetGeometrySubmap(0), std::invalid_argument);
    FeedGeometry(system, 1);
    system.Finish();
    EXPECT_TRUE(system.IsFinished());
    EXPECT_EQ(system.CaptureMapView()->poses->frame_count, 2u);
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, GeometryQuerySeesSealAtSamePoseFrontier) {
  const auto options = GeometryOptionsForSystem();
  {
    LivoSystem system(options);
    for (int i = 0; i < 3; ++i) FeedGeometry(system, i);
    const auto active = system.GetGeometrySubmap(1);
    ASSERT_EQ(active.membership.state, OnlineSubmapState::kActive);
    system.Finish();
    const auto sealed = system.GetGeometrySubmap(1);
    EXPECT_EQ(sealed.frame_count, active.frame_count);
    EXPECT_EQ(sealed.pose_version, active.pose_version);
    EXPECT_EQ(sealed.membership.state, OnlineSubmapState::kSealed);
    EXPECT_GT(sealed.membership.membership_revision,
              active.membership.membership_revision);
  }
  std::filesystem::remove_all(options.exporter.directory);
}

TEST(GeometrySystemTest, GeometryDoesNotChangeFrontendResults) {
  for (const auto mode :
       {FrontendMode::kLidarOnly, FrontendMode::kLidarInertial,
        FrontendMode::kLidarInertialVisual}) {
    auto options = test::Options(mode);
    options.keyframes.enabled = options.submaps.enabled = true;
    options.keyframes.time_threshold = 0;
    options.submap_mode = SubmapMode::kOnline;
    const auto baseline = test::RunSystemWithKeyframes(options);
    const auto root = options.exporter.directory;
    options.exporter.directory /= "geometry";
    options.geometry.enabled = true;
    const auto geometry = test::RunSystemWithKeyframes(options);
    EXPECT_EQ(geometry.states, baseline.states);
    EXPECT_EQ(geometry.clouds, baseline.clouds);
    EXPECT_EQ(geometry.image_hashes, baseline.image_hashes);
    std::filesystem::remove_all(root);
  }
}

TEST(GeometrySystemTest, PoseCorrectionsPreserveLocalDataWhenRigid) {
  auto options = GeometryOptionsForSystem();
  {
    LivoSystem system(options);
    for (int i = 0; i < 5; ++i) FeedGeometry(system, i);
    const auto original = system.GetGeometrySubmap(0);
    const auto poses = system.GetPoseSnapshot();
    PoseUpdate update{poses->version, poses->frame_count, poses->poses};
    for (auto& pose : update.poses) pose.map_from_body.translation.x() += 10;
    system.ApplyPoseUpdate(update);
    const auto corrected = system.GetGeometrySubmap(0);
    EXPECT_EQ(corrected.data.get(), original.data.get());
    EXPECT_EQ(corrected.pose_version, 1u);
    EXPECT_EQ(corrected.representation_revision,
              original.representation_revision);
    EXPECT_NEAR(corrected.parent_from_submap.translation.x() -
                    original.parent_from_submap.translation.x(),
                10, 1e-9);
    FeedGeometry(system, 5);
    system.Finish();
  }
  std::filesystem::remove_all(options.exporter.directory);
}

}  // namespace
}  // namespace livo_atlas
