#include "livo_atlas/ros_common/sensor_queue.h"

#include <gtest/gtest.h>

#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>

#include "core/fixtures.h"
#include "livo_atlas/io/loop_closure_store.h"
#include "ros_common/processing.h"

namespace livo_atlas::ros_detail {
namespace {

class SensorQueueTest : public testing::Test {
 protected:
  void TearDown() override {
    std::filesystem::remove_all(options_.exporter.directory);
  }

  SystemOptions options_ = test::Options(FrontendMode::kLidarOnly);
};

TEST_F(SensorQueueTest, PreservesDriverFixAnchorOrderAndImageFifo) {
  options_.frontend.imu.enabled = options_.image_enabled = true;
  options_.driver_fix = true;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  const cv::Mat image(1, 1, CV_8UC3, cv::Scalar(1, 2, 3));
  ASSERT_TRUE(input.Push(test::Scan(100)));
  ASSERT_TRUE(input.Push(Imu{100.75, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Push(TimedImage{101.7, image}));
  ASSERT_TRUE(input.Push(test::Scan(101)));
  ASSERT_TRUE(input.Push(Imu{100.15}));
  ASSERT_TRUE(input.Push(TimedImage{101.8, image}));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kWaiting);
  const auto counts = system.GetSensorBufferCounts();
  EXPECT_EQ(counts.lidar, 2u);
  // The two IMUs map to 99.75 and 101.15 with the corresponding LiDAR
  // anchors. Applying both scans first would reject the second IMU.
  EXPECT_EQ(counts.imu, 2u);
  EXPECT_EQ(counts.image, 2u);
}

TEST_F(SensorQueueTest, BoundsEachStepAndDrainsAllReadyInput) {
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  for (int scan = 0; scan < 40; ++scan) {
    ASSERT_TRUE(input.Push(test::Scan(100 + scan * 0.05)));
  }
  EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 31u);
  DrainSensors(input, system);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_FALSE(input.Push(test::Scan(103)));
  DrainSensors(input, system);
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
}

TEST_F(SensorQueueTest, RetainsUnsynchronizedInputForShutdownDiagnostics) {
  options_.frontend.imu.enabled = true;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  ASSERT_TRUE(input.Push(test::Scan(100)));
  DrainSensors(input, system);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
}

TEST_F(SensorQueueTest, DrainsReadyScansBeforeRefillingAFullSystemQueue) {
  options_.sensor_buffer.max_lidar_scans = 2;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  ASSERT_TRUE(input.Push(test::Scan(100)));
  ASSERT_TRUE(input.Push(test::Scan(100.1)));
  ASSERT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
  ASSERT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  ASSERT_TRUE(input.Push(test::Scan(100.2)));
  ASSERT_TRUE(input.Push(test::Scan(100.3)));
  EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
  EXPECT_NO_THROW(DrainSensors(input, system));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(SensorQueueTest, DrainsReadyScansWithATightTimeSpan) {
  options_.sensor_buffer.max_span_s = 0.1;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  ASSERT_TRUE(input.Push(test::Scan(100)));
  ASSERT_TRUE(input.Push(test::Scan(100.2)));
  EXPECT_NO_THROW(DrainSensors(input, system));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(SensorQueueTest, ProcessesReadyScansBeforeExceedingTheirSpan) {
  options_.sensor_buffer.max_span_s = 0.1;
  for (const double timestamp : {100.0, -0.9}) {
    SCOPED_TRACE(timestamp);
    LivoSystem system(options_);
    SensorQueue input(options_.sensor_buffer, false);
    ASSERT_TRUE(input.Push(test::Scan(timestamp)));
    ASSERT_TRUE(input.Push(test::Scan(timestamp + 0.2)));
    EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
    EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
    EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kWaiting);
  }
}

TEST_F(SensorQueueTest, WaitingContinuesAfterFullBatch) {
  options_.frontend.imu.enabled = true;
  options_.buffer_before_first_lidar = true;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  for (int imu = 0; imu < 33; ++imu) {
    ASSERT_TRUE(input.Push(Imu{100 + imu * 0.01}));
  }

  const auto first = ProcessSensors(input, system, {});
  EXPECT_EQ(first.status, SyncStatus::kWaiting);
  EXPECT_TRUE(first.more_work);
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 32u);

  const auto second = ProcessSensors(input, system, {});
  EXPECT_EQ(second.status, SyncStatus::kWaiting);
  EXPECT_FALSE(second.more_work);
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 33u);
}

TEST_F(SensorQueueTest, WaitingContinuesAfterTransferringBlockedHead) {
  options_.frontend.imu.enabled = true;
  options_.propagate_imu = true;
  options_.sensor_buffer.max_imu_samples = 3;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  ASSERT_TRUE(input.Push(test::Scan(100)));
  ASSERT_TRUE(input.Push(Imu{100.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Push(Imu{100.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
  ASSERT_TRUE(input.Push(test::Scan(101)));
  ASSERT_TRUE(input.Push(Imu{100.75, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Push(Imu{101.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Push(Imu{101.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
  ASSERT_EQ(system.GetSensorBufferCounts().propagation_imu, 3u);

  ASSERT_TRUE(system.AddLidar(test::Scan(101.25)));
  ASSERT_TRUE(input.Push(Imu{101.375, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  const auto waiting = ProcessSensors(input, system, {});
  EXPECT_EQ(waiting.status, SyncStatus::kWaiting);
  EXPECT_TRUE(waiting.more_work);
  EXPECT_EQ(input.Front(), nullptr);

  EXPECT_EQ(ProcessSensors(input, system, {}).status, SyncStatus::kReady);
}

TEST_F(SensorQueueTest, DroppedImageKeepsProcessingRunnable) {
  options_.frontend.imu.enabled = options_.image_enabled = true;
  LivoSystem system(options_);
  SensorQueue input(options_.sensor_buffer, false);
  ASSERT_TRUE(input.Push(test::Scan(100)));
  ASSERT_TRUE(input.Push(Imu{100.125}));
  ASSERT_TRUE(input.Push(TimedImage{100, {}}));

  const auto dropped = ProcessSensors(input, system, {});
  EXPECT_EQ(dropped.status, SyncStatus::kImageDropped);
  EXPECT_TRUE(dropped.more_work);
  EXPECT_EQ(input.Front(), nullptr);
  EXPECT_FALSE(ProcessSensors(input, system, {}).more_work);
}

TEST_F(SensorQueueTest, OverflowNotifiesOnce) {
  options_.sensor_buffer.max_lidar_scans = 1;
  int notifications = 0;
  std::exception_ptr notified_error;
  SensorQueue* owner = nullptr;
  SensorQueue input(options_.sensor_buffer, false, [&] {
    ++notifications;
    try {
      owner->RethrowFailure();
    } catch (...) {
      notified_error = std::current_exception();
    }
  });
  owner = &input;

  ASSERT_TRUE(input.Push(test::Scan(100)));
  EXPECT_EQ(notifications, 1);
  EXPECT_FALSE(notified_error);
  EXPECT_FALSE(input.Push(test::Scan(101)));
  EXPECT_EQ(notifications, 2);
  ASSERT_TRUE(notified_error);
  EXPECT_THROW(std::rethrow_exception(notified_error), std::overflow_error);
  EXPECT_FALSE(input.Push(test::Scan(102)));
  input.Fail(std::make_exception_ptr(std::runtime_error("later failure")));
  input.Close();
  EXPECT_EQ(notifications, 2);
  EXPECT_THROW(input.RethrowFailure(), std::overflow_error);
}

TEST_F(SensorQueueTest, ReportsOnlyTheFirstCallbackError) {
  int notifications = 0;
  SensorQueue input(options_.sensor_buffer, false, [&] { ++notifications; });
  const auto first = std::make_exception_ptr(std::runtime_error("first error"));
  input.Fail(first);
  input.Fail(std::make_exception_ptr(std::runtime_error("later failure")));
  EXPECT_FALSE(input.Push(test::Scan(100)));
  EXPECT_EQ(notifications, 1);
  try {
    input.RethrowFailure();
    ADD_FAILURE() << "Expected the stored callback error";
  } catch (...) {
    EXPECT_EQ(std::current_exception(), first);
  }
}

TEST_F(SensorQueueTest,
       FirstOverflowFailsTheSessionAndLeavesAnIncompleteJournal) {
  options_.sensor_buffer.max_lidar_scans = 1;
  options_.sensor_buffer.max_imu_samples = 1;
  options_.sensor_buffer.max_images = 1;
  options_.keyframes.enabled = options_.submaps.enabled = true;
  options_.submap_mode = SubmapMode::kOnline;
  options_.loop_closure.emplace();
  const auto dataset = options_.exporter.directory / "keyframes";
  {
    LivoSystem system(options_);
    SensorQueue input(options_.sensor_buffer, false);
    ASSERT_TRUE(input.Push(test::Scan(100)));
    ASSERT_TRUE(input.Push(Imu{100.01}));
    ASSERT_TRUE(input.Push(TimedImage{100.02, {}}));
    EXPECT_FALSE(input.Push(test::Scan(101)));
    EXPECT_FALSE(input.Push(Imu{101.01}));
    input.Fail(std::make_exception_ptr(std::runtime_error("later failure")));
    EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
    try {
      DrainSensors(input, system);
      ADD_FAILURE() << "Drain should report the first ingress failure";
    } catch (const std::overflow_error& error) {
      EXPECT_NE(std::string(error.what())
                    .find("ROS sensor input overflow: lidar count=1 limit=1"),
                std::string::npos);
    }
    EXPECT_THROW(system.Finish(), std::overflow_error);
    EXPECT_FALSE(system.IsFinished());
  }
  EXPECT_EQ(InspectLoopDataset(dataset).status,
            LoopRecoveryStatus::kIncomplete);
}

}  // namespace
}  // namespace livo_atlas::ros_detail
