#include "livo_atlas/ros_common/sensor_dispatcher.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <future>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "core/fixtures.h"
#include "livo_atlas/io/loop_closure_store.h"
#include "ros_common/processing.h"

namespace livo_atlas::ros_detail {
namespace {

constexpr auto kTimeout = std::chrono::seconds(5);

class DispatchGate {
 public:
  void Pause() {
    entered_.set_value();
    EXPECT_EQ(released_.get_future().wait_for(kTimeout),
              std::future_status::ready);
  }

  bool Wait() {
    const auto status = entered_.get_future().wait_for(kTimeout);
    return status == std::future_status::ready;
  }

  void Release() { released_.set_value(); }

 private:
  std::promise<void> entered_;
  std::promise<void> released_;
};

using DispatchStatus = SensorDispatcher::DispatchStatus;

TEST(SensorDispatchTest, DispatchesMeasurementsInEnqueueOrder) {
  const auto options = test::Options(FrontendMode::kLidarOnly);
  const std::vector<std::pair<Sensor, double>> expected{
      {Sensor::kLidar, 100},   {Sensor::kImu, 100.25},
      {Sensor::kImage, 99.9}, {Sensor::kLidar, 101},
      {Sensor::kImu, 100.125}};
  std::vector<std::pair<Sensor, double>> received;
  SensorDispatcher input(options.sensor_buffer, false, [&](auto measurement) {
    const double timestamp =
        std::visit([](const auto& sample) { return sample.timestamp; },
                   measurement);
    received.emplace_back(static_cast<Sensor>(measurement.index()), timestamp);
    return true;
  });
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.25}));
  ASSERT_TRUE(input.Add(TimedImage{99.9, {}}));
  ASSERT_TRUE(input.Add(test::Scan(101)));
  ASSERT_TRUE(input.Add(Imu{100.125}));
  EXPECT_TRUE(received.empty());

  for (std::size_t i = 0; i < expected.size(); ++i) {
    ASSERT_EQ(input.DispatchOne(), DispatchStatus::kDispatched);
  }
  EXPECT_EQ(input.DispatchOne(), DispatchStatus::kEmpty);
  EXPECT_EQ(received, expected);
}

TEST(SensorDispatchTest, DeferredHeadCanBeDispatchedOnce) {
  const auto options = test::Options(FrontendMode::kLidarOnly);
  int deliveries = 0;
  SensorDispatcher input(options.sensor_buffer, false, [&](auto measurement) {
    EXPECT_DOUBLE_EQ(std::get<LidarScan>(measurement).timestamp, 100);
    ++deliveries;
    return false;
  });
  ASSERT_TRUE(input.Add(test::Scan(100)));
  EXPECT_EQ(input.DispatchOne([](const auto&) { return true; }),
            DispatchStatus::kDeferred);
  EXPECT_TRUE(input.HasPending());
  EXPECT_EQ(deliveries, 0);

  EXPECT_EQ(input.DispatchOne(), DispatchStatus::kDispatched);
  EXPECT_EQ(input.DispatchOne(), DispatchStatus::kEmpty);
  EXPECT_EQ(deliveries, 1);
  testing::internal::CaptureStderr();
  input.LogSensorStats({}, {});
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("system_rejected=1"), std::string::npos);
}

TEST(SensorDispatchTest, ProducerCanEnqueueDuringCapacityCheckAndDelivery) {
  auto options = test::Options(FrontendMode::kLidarOnly);
  options.sensor_buffer.max_lidar_scans = 1;
  for (const bool during_check : {false, true}) {
    SCOPED_TRACE(during_check);
    DispatchGate gate;
    SensorDispatcher input(options.sensor_buffer, false, [&](auto) {
      if (!during_check) gate.Pause();
      return true;
    });
    ASSERT_TRUE(input.Add(test::Scan(100)));
    auto consumer = std::async(std::launch::async, [&] {
      return input.DispatchOne([&](const auto&) {
        if (during_check) gate.Pause();
        return false;
      });
    });
    const bool entered = gate.Wait();
    auto producer = std::async(std::launch::async, [&] {
      // During delivery, the scan has already freed its slot. During the
      // preflight check, append to the available IMU queue instead.
      return during_check ? input.Add(Imu{100.125})
                          : input.Add(test::Scan(101));
    });
    const auto enqueued = producer.wait_for(kTimeout / 2);
    gate.Release();

    EXPECT_TRUE(entered);
    EXPECT_EQ(enqueued, std::future_status::ready);
    EXPECT_TRUE(producer.get());
    EXPECT_EQ(consumer.get(), DispatchStatus::kDispatched);
    EXPECT_TRUE(input.HasPending());
  }
}

TEST(SensorDispatchTest, RechecksFailureAfterCapacityCheck) {
  const auto options = test::Options(FrontendMode::kLidarOnly);
  const auto error = std::make_exception_ptr(std::runtime_error("first error"));
  int deliveries = 0;
  SensorDispatcher input(options.sensor_buffer, false, [&](auto) {
    ++deliveries;
    return true;
  });
  ASSERT_TRUE(input.Add(test::Scan(100)));
  DispatchGate gate;
  auto consumer = std::async(std::launch::async, [&] {
    return input.DispatchOne([&](const auto&) {
      gate.Pause();
      return false;
    });
  });
  const bool entered = gate.Wait();
  auto producer = std::async(std::launch::async, [&] { input.Fail(error); });
  const auto failed = producer.wait_for(kTimeout / 2);
  gate.Release();

  EXPECT_TRUE(entered);
  EXPECT_EQ(failed, std::future_status::ready);
  producer.get();
  try {
    consumer.get();
    ADD_FAILURE() << "Expected the stored callback error";
  } catch (...) {
    EXPECT_EQ(std::current_exception(), error);
  }
  EXPECT_EQ(deliveries, 0);
  EXPECT_THROW(input.HasPending(), std::runtime_error);
}

class SensorDispatcherTest : public testing::Test {
 protected:
  void TearDown() override {
    std::filesystem::remove_all(options_.exporter.directory);
  }

  SystemOptions options_ = test::Options(FrontendMode::kLidarOnly);
};

TEST_F(SensorDispatcherTest, PreservesDriverFixAnchorOrderAndImageFifo) {
  options_.frontend.imu.enabled = options_.image_enabled = true;
  options_.driver_fix = true;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  const cv::Mat image(1, 1, CV_8UC3, cv::Scalar(1, 2, 3));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.25, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Add(TimedImage{101.7, image}));
  ASSERT_TRUE(input.Add(test::Scan(101)));
  ASSERT_TRUE(input.Add(Imu{100.125}));
  ASSERT_TRUE(input.Add(TimedImage{101.8, image}));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_EQ(
      ProcessSensors(input, system, {}).sync_status,
      SyncStatus::kWaiting);
  const auto counts = system.GetSensorBufferCounts();
  EXPECT_EQ(counts.lidar, 2u);
  // The two IMUs map to 100.25 and 101.125 with the corresponding LiDAR
  // anchors. Applying both scans first would reject the second IMU.
  EXPECT_EQ(counts.imu, 2u);
  EXPECT_EQ(counts.image, 2u);
}

TEST_F(SensorDispatcherTest, BoundsEachStepAndDrainsAllReadyInput) {
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  for (int scan = 0; scan < 40; ++scan) {
    ASSERT_TRUE(input.Add(test::Scan(100 + scan * 0.05)));
  }
  EXPECT_EQ(ProcessSensors(input, system, {}).sync_status, SyncStatus::kReady);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 31u);
  DrainSensors(input, system);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_FALSE(input.Add(test::Scan(103)));
  DrainSensors(input, system);
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
}

TEST_F(SensorDispatcherTest, RetainsUnsynchronizedInputForShutdownDiagnostics) {
  options_.frontend.imu.enabled = true;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  DrainSensors(input, system);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
}

TEST_F(SensorDispatcherTest, DrainsReadyScansBeforeRefillingAFullSystemQueue) {
  options_.sensor_buffer.max_lidar_scans = 2;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(test::Scan(100.1)));
  ASSERT_EQ(ProcessSensors(input, system, {}).sync_status, SyncStatus::kReady);
  ASSERT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  ASSERT_TRUE(input.Add(test::Scan(100.2)));
  ASSERT_TRUE(input.Add(test::Scan(100.3)));
  EXPECT_EQ(ProcessSensors(input, system, {}).sync_status, SyncStatus::kReady);
  EXPECT_NO_THROW(DrainSensors(input, system));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(SensorDispatcherTest, DrainsReadyScansWithATightTimeSpan) {
  options_.sensor_buffer.max_span_s = 0.1;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(test::Scan(100.2)));
  EXPECT_NO_THROW(DrainSensors(input, system));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(SensorDispatcherTest, ProcessesReadyScansBeforeExceedingTheirSpan) {
  options_.sensor_buffer.max_span_s = 0.1;
  for (const double timestamp : {100.0, -0.9}) {
    SCOPED_TRACE(timestamp);
    LivoSystem system(options_);
    SensorDispatcher input(options_.sensor_buffer, false,
                           MakeMeasurementCallback(system));
    ASSERT_TRUE(input.Add(test::Scan(timestamp)));
    ASSERT_TRUE(input.Add(test::Scan(timestamp + 0.2)));
    EXPECT_EQ(
        ProcessSensors(input, system, {}).sync_status,
        SyncStatus::kReady);
    EXPECT_EQ(
        ProcessSensors(input, system, {}).sync_status,
        SyncStatus::kReady);
    EXPECT_EQ(
        ProcessSensors(input, system, {}).sync_status,
        SyncStatus::kWaiting);
  }
}

TEST_F(SensorDispatcherTest, WaitingContinuesAfterFullBatch) {
  options_.frontend.imu.enabled = true;
  options_.buffer_before_first_lidar = true;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  for (int imu = 0; imu < 33; ++imu) {
    ASSERT_TRUE(input.Add(Imu{100 + imu * 0.01}));
  }

  const auto first = ProcessSensors(input, system, {});
  EXPECT_EQ(first.sync_status, SyncStatus::kWaiting);
  EXPECT_TRUE(first.needs_sensor_step);
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 32u);

  const auto second = ProcessSensors(input, system, {});
  EXPECT_EQ(second.sync_status, SyncStatus::kWaiting);
  EXPECT_FALSE(second.needs_sensor_step);
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 33u);
}

TEST_F(SensorDispatcherTest, WaitingContinuesAfterTransferringBlockedHead) {
  options_.frontend.imu.enabled = true;
  options_.propagate_imu = true;
  options_.sensor_buffer.max_imu_samples = 3;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Add(Imu{100.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_EQ(ProcessSensors(input, system, {}).sync_status, SyncStatus::kReady);
  ASSERT_TRUE(input.Add(test::Scan(101)));
  ASSERT_TRUE(input.Add(Imu{100.75, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Add(Imu{101.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(input.Add(Imu{101.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_EQ(ProcessSensors(input, system, {}).sync_status, SyncStatus::kReady);
  ASSERT_EQ(system.GetSensorBufferCounts().propagation_imu, 3u);

  ASSERT_TRUE(system.AddLidar(test::Scan(101.25)));
  ASSERT_TRUE(input.Add(Imu{101.375, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  const auto waiting = ProcessSensors(input, system, {});
  EXPECT_EQ(waiting.sync_status, SyncStatus::kWaiting);
  EXPECT_TRUE(waiting.needs_sensor_step);
  EXPECT_FALSE(input.HasPending());

  EXPECT_EQ(ProcessSensors(input, system, {}).sync_status, SyncStatus::kReady);
}

TEST_F(SensorDispatcherTest, DroppedImageKeepsProcessingRunnable) {
  options_.frontend.imu.enabled = options_.image_enabled = true;
  LivoSystem system(options_);
  SensorDispatcher input(options_.sensor_buffer, false,
                         MakeMeasurementCallback(system));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.125}));
  ASSERT_TRUE(input.Add(TimedImage{100, {}}));

  const auto dropped = ProcessSensors(input, system, {});
  EXPECT_EQ(dropped.sync_status, SyncStatus::kImageDropped);
  EXPECT_TRUE(dropped.needs_sensor_step);
  EXPECT_FALSE(input.HasPending());
  EXPECT_FALSE(ProcessSensors(input, system, {}).needs_sensor_step);
}

TEST_F(SensorDispatcherTest, OverflowNotifiesOnce) {
  options_.sensor_buffer.max_lidar_scans = 1;
  int notifications = 0;
  std::exception_ptr notified_error;
  SensorDispatcher* owner = nullptr;
  SensorDispatcher input(
      options_.sensor_buffer, false, [](auto) { return true; },
      [&] {
        ++notifications;
        try {
          owner->RethrowFailure();
        } catch (...) {
          notified_error = std::current_exception();
        }
      });
  owner = &input;

  ASSERT_TRUE(input.Add(test::Scan(100)));
  EXPECT_EQ(notifications, 1);
  EXPECT_FALSE(notified_error);
  EXPECT_FALSE(input.Add(test::Scan(101)));
  EXPECT_EQ(notifications, 2);
  ASSERT_TRUE(notified_error);
  EXPECT_THROW(std::rethrow_exception(notified_error), std::overflow_error);
  EXPECT_FALSE(input.Add(test::Scan(102)));
  input.Fail(std::make_exception_ptr(std::runtime_error("later failure")));
  input.Close();
  EXPECT_EQ(notifications, 2);
  EXPECT_THROW(input.RethrowFailure(), std::overflow_error);
}

TEST_F(SensorDispatcherTest, ReportsOnlyTheFirstCallbackError) {
  int notifications = 0;
  SensorDispatcher input(
      options_.sensor_buffer, false, [](auto) { return true; },
      [&] { ++notifications; });
  const auto first = std::make_exception_ptr(std::runtime_error("first error"));
  input.Fail(first);
  input.Fail(std::make_exception_ptr(std::runtime_error("later failure")));
  EXPECT_FALSE(input.Add(test::Scan(100)));
  EXPECT_EQ(notifications, 1);
  try {
    input.RethrowFailure();
    ADD_FAILURE() << "Expected the stored callback error";
  } catch (...) {
    EXPECT_EQ(std::current_exception(), first);
  }
}

TEST_F(SensorDispatcherTest,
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
    SensorDispatcher input(options_.sensor_buffer, false,
                           MakeMeasurementCallback(system));
    ASSERT_TRUE(input.Add(test::Scan(100)));
    ASSERT_TRUE(input.Add(Imu{100.01}));
    ASSERT_TRUE(input.Add(TimedImage{100.02, {}}));
    EXPECT_FALSE(input.Add(test::Scan(101)));
    EXPECT_FALSE(input.Add(Imu{101.01}));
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
