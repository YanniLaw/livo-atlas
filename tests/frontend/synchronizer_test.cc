#include "livo_atlas/sensor/synchronizer.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <opencv2/core.hpp>
#include <vector>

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

TEST(SynchronizerScanTest, RejectsCoveredScanWithoutConsumingImu) {
  for (const auto mode :
       {FrontendMode::kLidarOnly, FrontendMode::kLidarInertial}) {
    SensorSynchronizer synchronizer(mode);
    SensorBuffers buffers;
    buffers.point_clouds.push_back(MakeCloud(100, {0, 500}));
    buffers.imu.push_back(
        {100.5, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    buffers.latest_imu_time = 100.5;
    SynchronizedUpdate update;
    ASSERT_EQ(synchronizer.TrySynchronize(&buffers, -1, &update),
              SyncStatus::kReady);
    buffers.point_clouds.push_back(MakeCloud(100.125, {0, 312.5}));
    buffers.imu.push_back(
        {100.5625, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    ASSERT_EQ(synchronizer.TrySynchronize(&buffers, 100.5, &update),
              SyncStatus::kStaleCloud);
    EXPECT_TRUE(buffers.point_clouds.empty());
    ASSERT_EQ(buffers.imu.size(), mode == FrontendMode::kLidarOnly ? 2u : 1u);
  }
}

TEST(SynchronizerScanTest, AcceptsFirstNegativeTimeAndRejectsLaterCoveredTime) {
  SensorSynchronizer synchronizer(FrontendMode::kLidarOnly);
  SensorBuffers buffers;
  buffers.point_clouds.push_back(MakeCloud(-2, {0, 125}));
  SynchronizedUpdate update;
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers, -1, &update),
            SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(update.timestamp, -1.875);
  buffers.point_clouds.push_back(MakeCloud(-1.95, {0, 25}));
  EXPECT_EQ(synchronizer.TrySynchronize(&buffers, -1.875, &update),
            SyncStatus::kStaleCloud);
  buffers.point_clouds.push_back(MakeCloud(-1.8, {0, 125}));
  EXPECT_EQ(synchronizer.TrySynchronize(&buffers, -1.875, &update),
            SyncStatus::kReady);
}

TEST(SynchronizerCutTest, RepartitionsRemainderWithoutNewScans) {
  for (double epoch : {100.0, -2.0}) {
    SensorSynchronizer synchronizer;
    SensorBuffers buffers;
    buffers.point_clouds.push_back(MakeCloud(epoch, {0, 25, 50, 75, 100, 125}));
    buffers.imu.push_back(
        {epoch + .125, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    SynchronizedUpdate update;
    const std::vector<std::vector<float>> expected = {{2, 3}, {4}, {5}};
    const std::array<double, 3> cuts = {.05, .075, .1};
    for (int i = 0; i < 3; ++i) {
      buffers.images.push_back({epoch + cuts[i], cv::Mat(2, 2, CV_8UC3)});
      ASSERT_EQ(synchronizer.TrySynchronize(&buffers, epoch, &update),
                SyncStatus::kReady);
      ASSERT_EQ(update.kind, UpdateKind::kLidarInertial);
      ASSERT_EQ(update.cloud->size(), expected[i].size());
      for (std::size_t j = 0; j < update.cloud->size(); ++j) {
        EXPECT_FLOAT_EQ((*update.cloud)[j].x, expected[i][j]);
        EXPECT_LT(update.reference_time +
                      PointTimeOffsetMs((*update.cloud)[j]) / 1000,
                  update.timestamp);
      }
      ASSERT_EQ(synchronizer.TrySynchronize(&buffers, epoch, &update),
                SyncStatus::kReady);
      EXPECT_EQ(update.kind, UpdateKind::kVisual);
    }
    // Extend coverage, then recover every original pending point once.
    auto next = MakeCloud(epoch + .125, {0, 125});
    next.cloud->front().x = 99;
    buffers.point_clouds.push_back(next);
    buffers.imu.push_back(
        {epoch + .25, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    buffers.images.push_back({epoch + .15, cv::Mat(2, 2, CV_8UC3)});
    ASSERT_EQ(synchronizer.TrySynchronize(&buffers, epoch, &update),
              SyncStatus::kReady);
    ASSERT_EQ(update.cloud->size(), 3u);
    EXPECT_FLOAT_EQ((*update.cloud)[0].x, 6);
    EXPECT_FLOAT_EQ((*update.cloud)[1].x, 7);
    EXPECT_FLOAT_EQ((*update.cloud)[2].x, 99);
  }
}

TEST(SynchronizerCutTest, UsesMaximumCoverageAndStableMergedTimes) {
  SensorSynchronizer synchronizer;
  SensorBuffers buffers;
  buffers.point_clouds.push_back(MakeCloud(100, {0, 100, 300}));
  auto second_scan = MakeCloud(100.05, {0, 50});
  second_scan.cloud->back().x = 33;
  buffers.point_clouds.push_back(second_scan);
  buffers.imu.push_back(
      {100.3, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
  buffers.images.push_back({100.2, cv::Mat(2, 2, CV_8UC3)});
  SynchronizedUpdate update;
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers, -1, &update),
            SyncStatus::kReady);
  ASSERT_EQ(update.cloud->size(), 4u);
  const std::array<float, 4> expected = {0, 50, 100, 100};
  for (int i = 0; i < 4; ++i)
    EXPECT_NEAR(PointTimeOffsetMs((*update.cloud)[i]), expected[i], 1e-4);
  // The equal-time point from the first scan precedes the second scan's point.
  EXPECT_FLOAT_EQ((*update.cloud)[2].x, 3);
  EXPECT_FLOAT_EQ((*update.cloud)[3].x, 33);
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

  SyncStatus Run() {
    return synchronizer_.TrySynchronize(&buffers_, estimate_time_, &output_);
  }

  void RunLivoRemainder(double image_time) {
    estimate_time_ = output_.timestamp;
    buffers_.point_clouds.push_back(MakeCloud(image_time + 0.125, {0, 125}));
    AddImu(image_time);
    ASSERT_EQ(Run(), SyncStatus::kReady);
    ASSERT_EQ(output_.kind, UpdateKind::kVisual);
    AddImage(image_time);
    ASSERT_EQ(Run(), SyncStatus::kReady);
    ASSERT_EQ(output_.kind, UpdateKind::kLidarInertial);
  }

  SensorBuffers buffers_;
  SensorSynchronizer synchronizer_;
  SynchronizedUpdate output_;
  double estimate_time_ = -1.0;
};

TEST_F(SynchronizerTest, WaitsForRequiredInputsWithoutConsuming) {
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  SensorSynchronizer lidar_inertial(FrontendMode::kLidarInertial);
  EXPECT_EQ(lidar_inertial.TrySynchronize(&buffers_, estimate_time_, &output_),
            SyncStatus::kWaiting);
  AddImu(100.125);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(buffers_.point_clouds.size(), 1);
  EXPECT_EQ(buffers_.imu.size(), 1);
}

TEST_F(SynchronizerTest, ReportsWaitReason) {
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kLidar);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kLidar);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kImu);
  AddImu(100.1875);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kImage);
  AddImage(100.25);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kLidarCoverage);

  buffers_.point_clouds.back() = MakeCloud(100.0, {0, 125, 250});
  buffers_.latest_imu_time = 100.25;
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kImuCoverage);
  AddImu(100.25);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kNone);
  estimate_time_ = output_.timestamp;
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.kind, UpdateKind::kVisual);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kNone);

  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  AddImu(100.375);
  AddImage(100.25);
  EXPECT_EQ(Run(), SyncStatus::kImageDropped);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kNone);
}

TEST_F(SynchronizerTest, LidarOnlyUsesLastPointWithoutImuOrImage) {
  synchronizer_ = SensorSynchronizer(FrontendMode::kLidarOnly);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 250, 125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.kind, UpdateKind::kLidarOnly);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  EXPECT_EQ(output_.cloud->size(), 3);
  EXPECT_TRUE(buffers_.point_clouds.empty());
}

TEST_F(SynchronizerTest, LioWaitsForUnroundedCoverageAndIncludesEndImu) {
  synchronizer_ = SensorSynchronizer(FrontendMode::kLidarInertial);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  AddImu(99.875);
  AddImu(100.125);
  AddImu(100.25);
  buffers_.latest_imu_time = std::nextafter(100.125, 0.0);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kImuCoverage);
  ASSERT_EQ(buffers_.imu.size(), 3);
  buffers_.latest_imu_time = 100.125;
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.imu.size(), 2);
  EXPECT_DOUBLE_EQ(output_.imu.front().timestamp, 99.875);
  EXPECT_DOUBLE_EQ(output_.imu.back().timestamp, 100.125);
  ASSERT_EQ(buffers_.imu.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.imu.front().timestamp, 100.25);
  EXPECT_DOUBLE_EQ(output_.reference_time, 100.0);
}

TEST_F(SynchronizerTest, RepeatedLioWaitKeepsFirstScan) {
  synchronizer_ = SensorSynchronizer(FrontendMode::kLidarInertial);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  const auto first = buffers_.point_clouds.front().cloud;
  AddImu(100.0625);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
  AddImu(100.125);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.cloud, first);
  ASSERT_EQ(buffers_.point_clouds.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.point_clouds.front().timestamp, 100.25);
}

TEST_F(SynchronizerTest, LivoCutsPointsStrictlyAndImuInclusively) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.kind, UpdateKind::kLidarInertial);
  ASSERT_EQ(output_.cloud->size(), 1);
  EXPECT_FLOAT_EQ(output_.cloud->front().x, 2);
  ASSERT_EQ(output_.imu.size(), 2);
  EXPECT_DOUBLE_EQ(output_.imu.front().timestamp, 100.0625);
  EXPECT_DOUBLE_EQ(output_.imu.back().timestamp, 100.125);
  ASSERT_EQ(buffers_.imu.size(), 1);
  EXPECT_DOUBLE_EQ(buffers_.imu.front().timestamp, 100.25);
  EXPECT_DOUBLE_EQ(output_.reference_time, 100.0);
  EXPECT_EQ(buffers_.images.size(), 1);
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.25));
  ASSERT_EQ(output_.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(output_.cloud->front().curvature, 0);
}

TEST_F(SynchronizerTest, ComparesPointTimesBeforeRoundingToFloatOffsets) {
  constexpr double kScanTime = 100;
  constexpr double kImageTime = kScanTime + 0.100000001;
  buffers_.point_clouds.push_back(MakeCloud(kScanTime, {100, 200}));
  AddImu(kImageTime);
  AddImage(kImageTime);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(output_.cloud->front().x, 2);
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.25));
  ASSERT_EQ(output_.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(output_.cloud->front().x, 3);
  EXPECT_FLOAT_EQ(PointTimeOffsetMs(output_.cloud->front()), 100);
}

TEST_F(SynchronizerTest, ExposureShiftsImageWindowOnly) {
  AddLivoInputs();
  buffers_.images.front().timestamp = 100.0;
  synchronizer_ =
      SensorSynchronizer(FrontendMode::kLidarInertialVisual, 0.125);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  EXPECT_DOUBLE_EQ(buffers_.images.front().timestamp, 100.0);
  EXPECT_EQ(output_.cloud->size(), 1);
}

TEST_F(SynchronizerTest, DropsOnlyOneImageBelowStaleThreshold) {
  AddLivoInputs();
  estimate_time_ = 100.0;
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
  estimate_time_ = 100.0;
  buffers_.images.front().timestamp = 100.0 + 0.00001;
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.cloud->size(), 1);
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
  EXPECT_EQ(output_.kind, UpdateKind::kWaiting);
  AddImu(100.125);
  EXPECT_EQ(Run(), SyncStatus::kReady);
}

TEST_F(SynchronizerTest, MultipleScansKeepOrderAndWindowOffsets) {
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 250}));
  buffers_.point_clouds.push_back(MakeCloud(100.125, {0, 125}));
  AddImu(100.25);
  AddImage(100.1875);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.cloud->size(), 2);
  EXPECT_FLOAT_EQ(output_.cloud->front().curvature, 0);
  EXPECT_FLOAT_EQ(output_.cloud->back().curvature, 125);
  EXPECT_TRUE(buffers_.point_clouds.empty());
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.25));
  EXPECT_TRUE(output_.cloud->empty());
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.375));
  ASSERT_EQ(output_.cloud->size(), 2u);
  EXPECT_FLOAT_EQ(output_.cloud->front().curvature, 0);
  EXPECT_FLOAT_EQ(output_.cloud->back().curvature, 0);
}

TEST_F(SynchronizerTest, RemainderRetainsPointsAtTheNextCutoff) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  estimate_time_ = 100.125;
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.kind, UpdateKind::kVisual);
  AddImage(100.25);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(output_.cloud->front().x, 3);
  EXPECT_FLOAT_EQ(output_.cloud->front().curvature, 0);
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.375));
  EXPECT_EQ(output_.cloud->size(), 2u);
}

TEST_F(SynchronizerTest, VisualOutputRetainsImageAfterQueuePop) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  estimate_time_ = 100.125;
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  EXPECT_DOUBLE_EQ(output_.reference_time, 100.125);
  EXPECT_TRUE(buffers_.images.empty());
  EXPECT_EQ(buffers_.imu.size(), 1);
}

TEST_F(SynchronizerTest, PendingVisualUsesPairedImageWithoutNewCloud) {
  AddLivoInputs();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.kind, UpdateKind::kLidarInertial);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  estimate_time_ = 100.125;
  ASSERT_TRUE(buffers_.point_clouds.empty());
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.kind, UpdateKind::kVisual);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kNone);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  EXPECT_TRUE(buffers_.images.empty());
  AddImage(100.375);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
}

TEST_F(SynchronizerTest, PendingVisualUsesPairedImageWithoutNewImu) {
  AddLivoInputs();
  buffers_.imu.pop_back();
  ASSERT_EQ(Run(), SyncStatus::kReady);
  ASSERT_EQ(output_.kind, UpdateKind::kLidarInertial);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  estimate_time_ = 100.125;
  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  ASSERT_TRUE(buffers_.imu.empty());
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_EQ(output_.kind, UpdateKind::kVisual);
  EXPECT_EQ(synchronizer_.wait_reason(), SyncWaitReason::kNone);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  EXPECT_TRUE(buffers_.images.empty());
  AddImage(100.375);
  EXPECT_EQ(Run(), SyncStatus::kWaiting);
}

TEST_F(SynchronizerTest, SinglePointLioIsRemovedBeforeChoosingTimeAnchor) {
  synchronizer_ = SensorSynchronizer(FrontendMode::kLidarInertial);
  buffers_.point_clouds.push_back(MakeCloud(99.0, {0}));
  buffers_.point_clouds.push_back(MakeCloud(100.0, {0, 125}));
  AddImu(100.125);
  EXPECT_EQ(Run(), SyncStatus::kInvalidCloud);
  EXPECT_DOUBLE_EQ(output_.reference_time, -1.0);
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(output_.reference_time, 100.0);
}

TEST_F(SynchronizerTest, InvalidCloudEndpointsAreRemoved) {
  synchronizer_ = SensorSynchronizer(FrontendMode::kLidarOnly);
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
      ASSERT_EQ(Run(), SyncStatus::kInvalidCloud);
      ASSERT_EQ(buffers_.point_clouds.size(), 1);
      ASSERT_EQ(Run(), SyncStatus::kReady);
      EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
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
  EXPECT_EQ(output_.cloud->size(), 3);
  EXPECT_TRUE(buffers_.point_clouds.empty());
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.25));
  EXPECT_TRUE(output_.cloud->empty());
  ASSERT_NO_FATAL_FAILURE(RunLivoRemainder(100.375));
  EXPECT_EQ(output_.cloud->size(), 1u);
}

TEST_F(SynchronizerTest, CuttingDoesNotRewriteInputCloud) {
  AddLivoInputs();
  const auto input = buffers_.point_clouds.front().cloud;
  estimate_time_ = 99.875;
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_FLOAT_EQ(output_.cloud->front().curvature, 125);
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
  synchronizer_ = SensorSynchronizer(FrontendMode::kLidarOnly);
  buffers_.point_clouds.push_back(MakeCloud(100.0, {125}));
  ASSERT_EQ(Run(), SyncStatus::kReady);
  EXPECT_DOUBLE_EQ(output_.timestamp, 100.125);
  EXPECT_EQ(output_.cloud->size(), 1);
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
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, 100.125, &update),
            SyncStatus::kReady);
  EXPECT_EQ(update.kind, UpdateKind::kVisual);
  EXPECT_EQ(update.image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
  EXPECT_FALSE(update.cloud);
  EXPECT_TRUE(update.imu.empty());
  const auto visual = update;

  buffers_.point_clouds.push_back(MakeCloud(100.25, {0, 125}));
  AddImage(100.25);
  ASSERT_EQ(synchronizer.TrySynchronize(&buffers_, 100.125, &update),
            SyncStatus::kReady);
  EXPECT_EQ(update.kind, UpdateKind::kLidarInertial);
  EXPECT_DOUBLE_EQ(update.reference_time, 100.125);
  EXPECT_DOUBLE_EQ(update.timestamp, 100.25);
  ASSERT_EQ(update.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(update.cloud->front().x, 3);
  EXPECT_FLOAT_EQ(PointTimeOffsetMs(update.cloud->front()), 0);
  ASSERT_EQ(first.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(first.cloud->front().x, 2);
  EXPECT_EQ(visual.image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
}

}  // namespace
}  // namespace livo_atlas
