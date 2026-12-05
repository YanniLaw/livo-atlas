#include "livo_atlas/sensor/sensor_dispatcher.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <exception>
#include <filesystem>
#include <functional>
#include <future>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "core/fixtures.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/io/loop_closure_store.h"

namespace livo_atlas {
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

class EnqueueLog : public google::LogSink {
 public:
  explicit EnqueueLog(std::function<void(std::string_view)> on_enqueue)
      : on_enqueue_(std::move(on_enqueue)) {
    google::AddLogSink(this);
  }

  ~EnqueueLog() override { google::RemoveLogSink(this); }

  void send(google::LogSeverity, const char*, const char*, int,
            const std::tm*, const char* message,
            std::size_t message_len) override {
    const std::string_view text(message, message_len);
    if (text.find("_enqueue_wait seconds=") != std::string_view::npos) {
      on_enqueue_(text);
    }
  }

 private:
  const std::function<void(std::string_view)> on_enqueue_;
};

TEST(SensorDispatchTest, NotifiesBeforeDeferredEnqueueTimingOutput) {
  FlushStageTimings();
  InitializeStageTimings();
  const auto options = test::Options(FrontendMode::kLidarOnly);
  int notifications = 0;
  std::vector<int> notifications_at_log;
  std::vector<std::int64_t> notification_times;
  std::vector<std::int64_t> enqueue_times;
  EnqueueLog log([&](std::string_view text) {
    notifications_at_log.push_back(notifications);
    const auto position = text.find(" time_ns=");
    if (position == std::string_view::npos) {
      ADD_FAILURE() << "Enqueue timing has no sampling timestamp";
      return;
    }
    enqueue_times.push_back(std::stoll(std::string(text.substr(position + 9))));
  });
  SensorDispatcher input(options.sensor_buffer, true, [](auto) { return true; },
                         [&] {
                           ++notifications;
                           notification_times.push_back(
                               std::chrono::duration_cast<
                                   std::chrono::nanoseconds>(
                                   SteadyClock::now().time_since_epoch())
                                   .count());
                         });

  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.25}));
  ASSERT_TRUE(input.Add(TimedImage{99.9, {}}));

  EXPECT_EQ(notifications, 3);
  EXPECT_TRUE(notifications_at_log.empty());
  EXPECT_TRUE(input.Close());
  FlushStageTimings();
  EXPECT_EQ(notifications_at_log, (std::vector<int>{3, 3, 3}));
  ASSERT_EQ(enqueue_times.size(), 3u);
  ASSERT_EQ(notification_times.size(), 3u);
  for (std::size_t i = 0; i < enqueue_times.size(); ++i) {
    EXPECT_LE(enqueue_times[i], notification_times[i]);
  }
}

template <typename Operation>
void ExpectError(const std::exception_ptr& error, Operation operation) {
  try {
    operation();
    ADD_FAILURE() << "Expected the first terminal error";
  } catch (...) {
    EXPECT_EQ(std::current_exception(), error);
  }
}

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
  EXPECT_EQ(input.GetStats()[0].system_rejected, 1u);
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
  const cv::Mat image(1, 1, CV_8UC3, cv::Scalar(1, 2, 3));
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(Imu{100.25, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.Enqueue(TimedImage{101.7, image}));
  ASSERT_TRUE(system.Enqueue(test::Scan(101)));
  ASSERT_TRUE(system.Enqueue(Imu{100.125}));
  ASSERT_TRUE(system.Enqueue(TimedImage{101.8, image}));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_EQ(
      system.ProcessSensors({}).sync_status,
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
  for (int scan = 0; scan < 40; ++scan) {
    ASSERT_TRUE(system.Enqueue(test::Scan(100 + scan * 0.05)));
  }
  EXPECT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 31u);
  system.DrainSensors();
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_FALSE(system.Enqueue(test::Scan(103)));
  system.DrainSensors();
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
}

TEST_F(SensorDispatcherTest, SynchronousAndQueuedMeasurementsAgree) {
  options_.frontend.imu.enabled = true;
  auto direct_options = options_;
  direct_options.exporter.directory /= "direct";
  LivoSystem direct(direct_options);
  LivoSystem queued(options_);
  std::vector<double> direct_states;
  std::vector<double> queued_states;
  const auto collect = [](std::vector<double>* states) {
    return [states](const FrontendResult& result, const auto&, double) {
      states->push_back(result.timestamp);
      const auto& estimate = result.estimate;
      states->insert(states->end(), estimate.pos_end.data(),
                     estimate.pos_end.data() + estimate.pos_end.size());
      states->insert(states->end(), estimate.rot_end.data(),
                     estimate.rot_end.data() + estimate.rot_end.size());
      states->insert(states->end(), estimate.cov.data(),
                     estimate.cov.data() + estimate.cov.size());
    };
  };
  for (const double scan_time : {100., 101., 102.}) {
    ASSERT_TRUE(direct.AddLidar(test::Scan(scan_time)));
    ASSERT_TRUE(queued.Enqueue(test::Scan(scan_time)));
    for (const double offset : {0.0625, 0.125}) {
      const Imu imu{scan_time + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}};
      ASSERT_TRUE(direct.AddImu(imu));
      ASSERT_TRUE(queued.Enqueue(imu));
    }
    EXPECT_EQ(direct.Update(collect(&direct_states)),
              queued.ProcessSensors(collect(&queued_states)).sync_status);
  }
  ASSERT_FALSE(direct_states.empty());
  EXPECT_EQ(direct_states, queued_states);
}

TEST_F(SensorDispatcherTest, SealDrainsTailAndRejectsConcurrentProducer) {
  options_.keyframes.enabled = options_.submaps.enabled = true;
  options_.keyframes.time_threshold = 0.5;
  options_.submap_mode = SubmapMode::kOnline;
  LivoSystem system(options_);
  DispatchGate seal_gate;
  system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
    if (update.keyframe && update.keyframe->id == 0) seal_gate.Pause();
  });
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(test::Scan(101)));
  auto owner = std::async(std::launch::async, [&] { system.SealInput(); });
  const bool entered = seal_gate.Wait();
  auto producer = std::async(std::launch::async,
                             [&] { return system.Enqueue(test::Scan(102)); });
  const auto enqueued = producer.wait_for(kTimeout / 2);
  seal_gate.Release();

  EXPECT_TRUE(entered);
  EXPECT_EQ(enqueued, std::future_status::ready);
  EXPECT_FALSE(producer.get());
  EXPECT_NO_THROW(owner.get());
  EXPECT_EQ(system.GetKeyframeReadView().frame_count(), 2u);
  EXPECT_FALSE(system.HasPendingInput());
  EXPECT_FALSE(system.Enqueue(test::Scan(103)));
}

TEST_F(SensorDispatcherTest, FinishDrainsAsynchronousScansAlreadyDispatched) {
  options_.keyframes.enabled = true;
  options_.keyframes.time_threshold = 0.5;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(test::Scan(101)));
  EXPECT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  EXPECT_FALSE(system.HasPendingInput());
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);

  system.Finish();
  EXPECT_EQ(system.GetKeyframeReadView().frame_count(), 2u);
  EXPECT_FALSE(system.Enqueue(test::Scan(102)));
}

TEST_F(SensorDispatcherTest, RetainsUnsynchronizedInputForShutdownDiagnostics) {
  options_.frontend.imu.enabled = true;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  system.DrainSensors();
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
}

TEST_F(SensorDispatcherTest, DrainsReadyScansBeforeRefillingAFullSystemQueue) {
  options_.sensor_buffer.max_lidar_scans = 2;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(test::Scan(100.1)));
  ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  ASSERT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  ASSERT_TRUE(system.Enqueue(test::Scan(100.2)));
  ASSERT_TRUE(system.Enqueue(test::Scan(100.3)));
  EXPECT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  EXPECT_NO_THROW(system.DrainSensors());
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(SensorDispatcherTest, DrainsReadyScansWithATightTimeSpan) {
  options_.sensor_buffer.max_span_s = 0.1;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(test::Scan(100.2)));
  EXPECT_NO_THROW(system.DrainSensors());
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(SensorDispatcherTest, ProcessesReadyScansBeforeExceedingTheirSpan) {
  options_.sensor_buffer.max_span_s = 0.1;
  for (const double timestamp : {100.0, -0.9}) {
    SCOPED_TRACE(timestamp);
    LivoSystem system(options_);
    ASSERT_TRUE(system.Enqueue(test::Scan(timestamp)));
    ASSERT_TRUE(system.Enqueue(test::Scan(timestamp + 0.2)));
    EXPECT_EQ(
        system.ProcessSensors({}).sync_status,
        SyncStatus::kReady);
    EXPECT_EQ(
        system.ProcessSensors({}).sync_status,
        SyncStatus::kReady);
    EXPECT_EQ(
        system.ProcessSensors({}).sync_status,
        SyncStatus::kWaiting);
  }
}

TEST_F(SensorDispatcherTest, WaitingContinuesAfterFullBatch) {
  options_.frontend.imu.enabled = true;
  options_.buffer_before_first_lidar = true;
  LivoSystem system(options_);
  for (int imu = 0; imu < 33; ++imu) {
    ASSERT_TRUE(system.Enqueue(Imu{100 + imu * 0.01}));
  }

  const auto first = system.ProcessSensors({});
  EXPECT_EQ(first.sync_status, SyncStatus::kWaiting);
  EXPECT_TRUE(first.needs_sensor_step);
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 32u);

  const auto second = system.ProcessSensors({});
  EXPECT_EQ(second.sync_status, SyncStatus::kWaiting);
  EXPECT_FALSE(second.needs_sensor_step);
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 33u);
}

TEST_F(SensorDispatcherTest, WaitingContinuesAfterTransferringBlockedHead) {
  options_.frontend.imu.enabled = true;
  options_.propagate_imu = true;
  options_.sensor_buffer.max_imu_samples = 3;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(Imu{100.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.Enqueue(Imu{100.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  ASSERT_TRUE(system.Enqueue(test::Scan(101)));
  ASSERT_TRUE(system.Enqueue(Imu{100.75, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.Enqueue(Imu{101.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.Enqueue(Imu{101.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  ASSERT_EQ(system.GetSensorBufferCounts().propagation_imu, 3u);

  ASSERT_TRUE(system.AddLidar(test::Scan(101.25)));
  ASSERT_TRUE(system.Enqueue(Imu{101.375, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  const auto waiting = system.ProcessSensors({});
  EXPECT_EQ(waiting.sync_status, SyncStatus::kWaiting);
  EXPECT_TRUE(waiting.needs_sensor_step);
  EXPECT_FALSE(system.HasPendingInput());

  EXPECT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
}

TEST_F(SensorDispatcherTest, DroppedImageKeepsProcessingRunnable) {
  options_.frontend.imu.enabled = options_.image_enabled = true;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(Imu{100.125}));
  ASSERT_TRUE(system.Enqueue(TimedImage{100, {}}));

  const auto dropped = system.ProcessSensors({});
  EXPECT_EQ(dropped.sync_status, SyncStatus::kImageDropped);
  EXPECT_TRUE(dropped.needs_sensor_step);
  EXPECT_FALSE(system.HasPendingInput());
  EXPECT_FALSE(system.ProcessSensors({}).needs_sensor_step);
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

TEST_F(SensorDispatcherTest, ProducerFailureStopsSynchronousInputAndUpdate) {
  LivoSystem system(options_);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  const auto first =
      std::make_exception_ptr(std::invalid_argument("input failed"));
  system.FailInput(first);

  ExpectError(first, [&] { system.Update({}); });
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  ExpectError(first, [&] { system.RethrowFailure(); });
  ExpectError(first, [&] { system.AddLidar(test::Scan(101)); });
  ExpectError(first, [&] { system.AddImu(Imu{101.25}); });
  ExpectError(first, [&] { system.AddImage(TimedImage{101.3, {}}); });
  ExpectError(first, [&] { system.Finish(); });
}

TEST_F(SensorDispatcherTest, OwnerAndProducerKeepFirstTerminalError) {
  for (const bool producer_failed_first : {false, true}) {
    SCOPED_TRACE(producer_failed_first);
    LivoSystem system(options_);
    ASSERT_TRUE(system.Enqueue(test::Scan(100)));
    const auto first = std::make_exception_ptr(std::runtime_error("first"));
    const auto second = std::make_exception_ptr(std::runtime_error("second"));
    if (producer_failed_first) {
      system.FailInput(first);
      system.RecordFailure(second);
    } else {
      system.RecordFailure(first);
      system.FailInput(second);
    }

    ExpectError(first, [&] { system.RethrowFailure(); });
    ExpectError(first, [&] { system.ProcessSensors({}); });
    ExpectError(first, [&] { system.DrainSensors(); });
    ExpectError(first, [&] { system.Finish(); });
    EXPECT_EQ(system.GetSensorQueueStats()[0].pending, 1u);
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
    ASSERT_TRUE(system.Enqueue(test::Scan(100)));
    ASSERT_TRUE(system.Enqueue(Imu{100.01}));
    ASSERT_TRUE(system.Enqueue(TimedImage{100.02, {}}));
    EXPECT_FALSE(system.Enqueue(test::Scan(101)));
    EXPECT_FALSE(system.Enqueue(Imu{101.01}));
    system.FailInput(std::make_exception_ptr(std::runtime_error("later failure")));
    EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
    try {
      system.DrainSensors();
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
}  // namespace livo_atlas
