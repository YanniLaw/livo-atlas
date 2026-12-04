#include "livo_atlas/sensor/synchronizer.h"

#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <limits>
#include <opencv2/core.hpp>

namespace livo_atlas {
namespace {

TimedPointCloud MakeCloud(double time, std::initializer_list<float> offsets) {
  TimedPointCloud measurement;
  measurement.timestamp = time;
  measurement.cloud.reset(new PointCloud);
  for (float offset : offsets) {
    Point point{};
    point.x = 2.0f + measurement.cloud->size();
    point.curvature = offset;
    measurement.cloud->push_back(point);
  }
  return measurement;
}

class SynchronizerTest : public ::testing::Test {
 protected:
  void AddImu(double time) {
    Imu measurement;
    measurement.timestamp = time;
    buffers_.imu.push_back(measurement);
    buffers_.latest_imu_time = time;
  }

  void AddImage(double time) {
    buffers_.images.push_back(
        {time, cv::Mat(1, 1, CV_8UC3, cv::Scalar(7, 8, 9))});
  }

  void AddLivoInputs() {
    buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125, 250}));
    AddImu(100.0);
    AddImu(100.0625);
    AddImu(100.125);
    AddImu(100.25);
    AddImage(100.125);
  }

  SyncStatus Run(FrontendMode mode = FrontendMode::kLidarInertialVisual,
                 double exposure = 0.0) {
    return SensorSynchronizer(mode, exposure)
        .TrySynchronize(&buffers_, &output_);
  }

  SensorBuffers buffers_;
  SynchronizedMeasurements output_;
};

TEST_F(SynchronizerTest, WaitsForRequiredInputsWithoutConsuming) {
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kWaiting);
  AddImu(100.125);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(buffers_.point_clouds.size(), 1);
  EXPECT_EQ(buffers_.imu.size(), 1);
}

TEST_F(SynchronizerTest, LidarOnlyUsesLastPointWithoutImuOrImage) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 250, 125}));
  ASSERT_EQ(Run(FrontendMode::kLidarOnly), SyncStatus::kReady);
  EXPECT_EQ(output_.update_kind, UpdateKind::kLidarOnly);
  EXPECT_DOUBLE_EQ(output_.scan_end_time, 100.125);
  ASSERT_EQ(output_.updates.size(), 1);
  EXPECT_DOUBLE_EQ(output_.updates.front().lidar_update_time, 100.125);
  EXPECT_EQ(output_.lidar_cloud->size(), 3);
  EXPECT_TRUE(buffers_.point_clouds.empty());
}

TEST_F(SynchronizerTest, LioWaitsForUnroundedCoverageAndIncludesEndImu) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  AddImu(99.875);
  AddImu(100.125);
  AddImu(100.25);
  buffers_.latest_imu_time = std::nextafter(100.125, 0.0);
  EXPECT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kWaiting);
  ASSERT_EQ(buffers_.imu.size(), 3);
  buffers_.latest_imu_time = 100.125;
  ASSERT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kReady);
  ASSERT_EQ(output_.updates.size(), 1);
  const auto& group = output_.updates.front();
  ASSERT_EQ(group.imu.size(), 2);
  EXPECT_DOUBLE_EQ(group.imu.front().timestamp, 99.875);
  EXPECT_DOUBLE_EQ(group.imu.back().timestamp, 100.125);
  ASSERT_EQ(buffers_.imu.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.imu.front().timestamp, 100.25);
  EXPECT_DOUBLE_EQ(output_.last_lidar_update_time, 100.0);
}

TEST_F(SynchronizerTest, RepeatedLioWaitKeepsFirstScan) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  const auto first = buffers_.point_clouds.front().cloud;
  AddImu(100.0625);
  EXPECT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kWaiting);
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  EXPECT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kWaiting);
  AddImu(100.125);
  ASSERT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kReady);
  EXPECT_EQ(output_.lidar_cloud, first);
  EXPECT_EQ(output_.current_cloud, first);
  ASSERT_EQ(buffers_.point_clouds.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.point_clouds.front().timestamp, 100.25);
}

TEST_F(SynchronizerTest, LivoCutsPointsStrictlyAndImuInclusively) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.update_kind, UpdateKind::kLidarInertial);
  ASSERT_EQ(output_.current_cloud->size(), 1);
  EXPECT_FLOAT_EQ(output_.current_cloud->front().x, 2);
  ASSERT_EQ(output_.next_cloud->size(), 2);
  EXPECT_FLOAT_EQ(output_.next_cloud->front().curvature, 0);
  EXPECT_FLOAT_EQ(output_.next_cloud->back().curvature, 125);
  ASSERT_EQ(output_.updates.size(), 1);
  ASSERT_EQ(output_.updates.front().imu.size(), 2);
  EXPECT_DOUBLE_EQ(output_.updates.front().imu.front().timestamp, 100.0625);
  EXPECT_DOUBLE_EQ(output_.updates.front().imu.back().timestamp, 100.125);
  ASSERT_EQ(buffers_.imu.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.imu.front().timestamp, 100.25);
  EXPECT_DOUBLE_EQ(output_.last_lidar_update_time, 100.0);
  EXPECT_EQ(buffers_.images.size(), 1);
}

TEST_F(SynchronizerTest, RoundsPointTimeAfterShiftingTheTimeOrigin) {
  constexpr double kScanTime = 100.0;
  constexpr double kImageTime = kScanTime + 0.100000001;
  buffers_.point_clouds.push_back(MakeCloud(kScanTime, {100.0f, 200.0f}));
  AddImu(kImageTime);
  AddImage(kImageTime);

  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.next_cloud->size(), 2u);
  const float expected_ms = 100.0 + (kScanTime - kImageTime) * 1000.0;
  ASSERT_LT(expected_ms, 0.0f);
  // The rounded cutoff includes this point in the next cloud. Shifting its
  // time origin before the final float conversion retains the small residual.
  EXPECT_EQ(PointTimeOffsetMs(output_.next_cloud->front()), expected_ms);
}

TEST_F(SynchronizerTest, ExposureShiftsImageWindowOnly) {
  AddLivoInputs();
  buffers_.images.front().timestamp = 100.0;
  ASSERT_EQ(Run(FrontendMode::kLidarInertialVisual, 0.125), SyncStatus::kReady);
  ASSERT_EQ(output_.updates.size(), 1);
  EXPECT_DOUBLE_EQ(output_.updates.front().lidar_update_time, 100.125);
  EXPECT_DOUBLE_EQ(buffers_.images.front().timestamp, 100.0);
  EXPECT_EQ(output_.current_cloud->size(), 1);
}

TEST_F(SynchronizerTest, DropsOnlyOneImageBelowStaleThreshold) {
  AddLivoInputs();
  output_.last_lidar_update_time = 100.0;
  buffers_.images.front().timestamp = std::nextafter(100.00001, 0.0);
  AddImage(100.125);
  EXPECT_EQ(Run(), SyncStatus::kImageDropped);
  ASSERT_EQ(buffers_.images.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.images.front().timestamp, 100.125);
  EXPECT_EQ(buffers_.point_clouds.size(), 1);
  EXPECT_EQ(buffers_.imu.size(), 4);
}

TEST_F(SynchronizerTest, AcceptsImageAtStaleThreshold) {
  AddLivoInputs();
  output_.last_lidar_update_time = 100.0;
  buffers_.images.front().timestamp = 100.0 + 0.00001;
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.current_cloud->size(), 1);
}

TEST_F(SynchronizerTest, IncompleteCoverageConsumesNothing) {
  AddLivoInputs();
  buffers_.point_clouds.back().cloud->back().curvature = 62.5;
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(buffers_.point_clouds.size(), 1);
  EXPECT_EQ(buffers_.images.size(), 1);
  EXPECT_EQ(buffers_.imu.size(), 4);
  buffers_.point_clouds.back().cloud->back().curvature = 250;
  buffers_.imu.pop_back();
  buffers_.imu.pop_back();
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(buffers_.imu.size(), 2);
  EXPECT_TRUE(output_.updates.empty());
  AddImu(100.125);
  EXPECT_EQ(Run(), SyncStatus::kReady);
}

TEST_F(SynchronizerTest, MultipleScansKeepOrderAndWindowOffsets) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 250}));
  buffers_.point_clouds.push_back(MakeCloud(100.125, {0, 125}));
  AddImu(100.25);
  AddImage(100.1875);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.current_cloud->size(), 2);
  EXPECT_FLOAT_EQ(output_.current_cloud->front().curvature, 0);
  EXPECT_FLOAT_EQ(output_.current_cloud->back().curvature, 125);
  ASSERT_EQ(output_.next_cloud->size(), 2);
  EXPECT_FLOAT_EQ(output_.next_cloud->front().curvature, 62.5);
  EXPECT_FLOAT_EQ(output_.next_cloud->back().curvature, 62.5);
  EXPECT_TRUE(buffers_.point_clouds.empty());
}

TEST_F(SynchronizerTest, RemainderIsCopiedIntoNextLioWithoutRepartition) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  output_.last_lidar_update_time = 100.125;
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.update_kind, UpdateKind::kVisual);
  AddImage(100.25);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.current_cloud->size(), 2);
  EXPECT_FLOAT_EQ(output_.current_cloud->front().x, 3);
  EXPECT_FLOAT_EQ(output_.current_cloud->back().x, 4);
  EXPECT_FLOAT_EQ(output_.current_cloud->back().curvature, 125);
  EXPECT_EQ(output_.next_cloud->size(), 2);
}

TEST_F(SynchronizerTest, VisualOutputRetainsImageAfterQueuePop) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  output_.last_lidar_update_time = 100.125;
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.updates.size(), 1);
  const auto& group = output_.updates.front();
  EXPECT_EQ(group.image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
  EXPECT_DOUBLE_EQ(group.visual_update_time, 100.125);
  EXPECT_DOUBLE_EQ(group.lidar_update_time, 100.125);
  EXPECT_TRUE(buffers_.images.empty());
  EXPECT_EQ(buffers_.imu.size(), 1);
}

TEST_F(SynchronizerTest, PendingVisualStillNeedsCloudQueue) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  output_.last_lidar_update_time = 100.125;
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(buffers_.images.size(), 1);
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.update_kind, UpdateKind::kVisual);
}

TEST_F(SynchronizerTest, PendingVisualStillNeedsImuQueue) {
  AddLivoInputs();
  buffers_.imu.pop_back();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  output_.last_lidar_update_time = 100.125;
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  AddImu(100.25);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.update_kind, UpdateKind::kVisual);
}

TEST_F(SynchronizerTest, SinglePointLioIsRemovedBeforeChoosingTimeAnchor) {
  buffers_.point_clouds.push_back(MakeCloud(99.0, {0}));
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  AddImu(100.125);
  EXPECT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kInvalidCloud);
  EXPECT_DOUBLE_EQ(output_.last_lidar_update_time, -1.0);
  ASSERT_EQ(Run(FrontendMode::kLidarInertial), SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(output_.last_lidar_update_time, 100.0);
}

TEST_F(SynchronizerTest, InvalidCloudEndpointsAreRemoved) {
  for (bool at_front : {false, true}) {
    for (bool null_cloud : {false, true}) {
      SCOPED_TRACE(::testing::Message() << at_front << ',' << null_cloud);
      buffers_.point_clouds.clear();
      buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
      auto invalid = MakeCloud(99.0, {});
      if (null_cloud) invalid.cloud.reset();
      if (at_front) {
        buffers_.point_clouds.push_front(invalid);
      } else {
        buffers_.point_clouds.push_back(invalid);
      }
      ASSERT_EQ(Run(FrontendMode::kLidarOnly), SyncStatus::kInvalidCloud);
      ASSERT_EQ(buffers_.point_clouds.size(), 1);
      ASSERT_EQ(Run(FrontendMode::kLidarOnly), SyncStatus::kReady);
      EXPECT_DOUBLE_EQ(output_.scan_end_time, 100.125);
    }
  }
}

TEST_F(SynchronizerTest, InvalidInteriorCloudIsSkippedDuringCut) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  buffers_.point_clouds.push_back({100.0625, {}});
  buffers_.point_clouds.push_back(MakeCloud(100.125, {0, 125}));
  AddImu(100.25);
  AddImage(100.1875);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.current_cloud->size(), 3);
  EXPECT_EQ(output_.next_cloud->size(), 1);
  EXPECT_TRUE(buffers_.point_clouds.empty());
}

TEST_F(SynchronizerTest, CuttingDoesNotRewriteInputCloud) {
  AddLivoInputs();
  const auto input = buffers_.point_clouds.front().cloud;
  output_.last_lidar_update_time = 99.875;
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_FLOAT_EQ(output_.current_cloud->front().curvature, 125);
  EXPECT_FLOAT_EQ(input->front().curvature, 0);
  EXPECT_FLOAT_EQ(input->at(1).curvature, 125);
  EXPECT_FLOAT_EQ(input->back().curvature, 250);
}

TEST_F(SynchronizerTest, LivoCoverageUsesQueuedImuTime) {
  AddLivoInputs();
  buffers_.imu.pop_back();
  buffers_.imu.pop_back();
  buffers_.latest_imu_time = 200.0;
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  AddImu(100.125);
  buffers_.latest_imu_time = 99.0;
  EXPECT_EQ(Run(), SyncStatus::kReady);
}

TEST_F(SynchronizerTest, LidarOnlyAcceptsSinglePoint) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {125}));
  ASSERT_EQ(Run(FrontendMode::kLidarOnly), SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(output_.scan_end_time, 100.125);
  EXPECT_EQ(output_.lidar_cloud->size(), 1);
}

TEST_F(SynchronizerTest, LioKeepsTheOutputWhileWaitingForImuCoverage) {
  SensorSynchronizer synchronizer(FrontendMode::kLidarInertial);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  const auto cloud = buffers_.point_clouds.front().cloud;
  AddImu(99.875);
  AddImu(100.125);
  buffers_.latest_imu_time = std::nextafter(100.125, 0.0);
  SynchronizedUpdate update;
  update.timestamp = 19.0;
  EXPECT_EQ(synchronizer.TrySynchronize(&buffers_, -1.0, &update),
            SyncStatus::kWaiting);
  EXPECT_DOUBLE_EQ(update.timestamp, 19.0);
  EXPECT_EQ(buffers_.imu.size(), 2u);

  buffers_.latest_imu_time = 100.125;
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, -1.0, &update),
            SyncStatus::kReady);
  EXPECT_EQ(update.kind, UpdateKind::kLidarInertial);
  EXPECT_EQ(update.cloud, cloud);
  EXPECT_DOUBLE_EQ(update.reference_time, 100.0);
  EXPECT_DOUBLE_EQ(update.timestamp, 100.125);
  ASSERT_EQ(update.imu.size(), 2u);
  EXPECT_DOUBLE_EQ(update.imu.back().timestamp, 100.125);
}

TEST_F(SynchronizerTest, LidarOnlyKeepsNegativeEstimateTimeAfterStartup) {
  SensorSynchronizer synchronizer(FrontendMode::kLidarOnly);
  buffers_.point_clouds.push_back(MakeCloud(-3.0, {0, 125}));
  SynchronizedUpdate update;
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, -1.0, &update),
            SyncStatus::kReady);

  buffers_.point_clouds.push_back(MakeCloud(-2.75, {0, 125}));
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, -2.875, &update),
            SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(update.reference_time, -2.875);
}

TEST_F(SynchronizerTest, RetainedLivoUpdateSurvivesTheNextCut) {
  SensorSynchronizer synchronizer;
  AddLivoInputs();
  SynchronizedUpdate update;
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, -1.0, &update),
            SyncStatus::kReady);
  const auto first = update;
  ASSERT_EQ(first.kind, UpdateKind::kLidarInertial);
  ASSERT_EQ(first.cloud->size(), 1u);
  EXPECT_DOUBLE_EQ(first.reference_time, 100.0);
  EXPECT_DOUBLE_EQ(first.timestamp, 100.125);
  EXPECT_EQ(buffers_.images.size(), 1u);
  EXPECT_EQ(synchronizer.TrySynchronize(&buffers_, 100.125, &update),
            SyncStatus::kWaiting);

  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, 100.125, &update),
            SyncStatus::kReady);
  EXPECT_EQ(update.kind, UpdateKind::kVisual);
  EXPECT_EQ(update.image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
  EXPECT_FALSE(update.cloud);
  EXPECT_TRUE(update.imu.empty());
  const auto visual = update;

  AddImage(100.25);
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, 100.125, &update),
            SyncStatus::kReady);
  EXPECT_EQ(update.kind, UpdateKind::kLidarInertial);
  EXPECT_DOUBLE_EQ(update.reference_time, 100.125);
  EXPECT_DOUBLE_EQ(update.timestamp, 100.25);
  ASSERT_EQ(update.cloud->size(), 2u);
  EXPECT_FLOAT_EQ(update.cloud->front().x, 3);
  EXPECT_FLOAT_EQ(PointTimeOffsetMs(update.cloud->back()), 125);
  ASSERT_EQ(first.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(first.cloud->front().x, 2);
  EXPECT_EQ(visual.image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
}

}  // namespace
}  // namespace livo_atlas
