#include "livo_atlas/sensor/sensor_dispatcher.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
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

class SensorTimingLog : public google::LogSink {
 public:
  explicit SensorTimingLog(std::function<void(std::string_view)> on_sample)
      : on_sample_(std::move(on_sample)) {
    google::AddLogSink(this);
  }

  ~SensorTimingLog() override { google::RemoveLogSink(this); }

  void send(google::LogSeverity, const char*, const char*, int,
            const std::tm*, const char* message,
            std::size_t message_len) override {
    const std::string_view text(message, message_len);
    if (text.find("livo_atlas timing stage=") != std::string_view::npos) {
      on_sample_(text);
    }
  }

 private:
  const std::function<void(std::string_view)> on_sample_;
};

TEST(SensorDispatchTest, NotifiesBeforeDeferredEnqueueTimingOutput) {
  FlushStageTimings();
  InitializeStageTimings();
  const auto options = test::Options(FrontendMode::kLidarOnly);
  int notifications = 0;
  std::vector<int> notifications_at_log;
  std::vector<std::int64_t> notification_times;
  std::vector<std::int64_t> enqueue_times;
  SensorTimingLog log([&](std::string_view text) {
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

std::int64_t TimeNs(SteadyClock::time_point time) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             time.time_since_epoch())
      .count();
}

std::int64_t SampleTimeNs(const std::string& sample) {
  const auto position = sample.find(" time_ns=");
  EXPECT_NE(position, std::string::npos);
  return position == std::string::npos
             ? 0
             : std::stoll(sample.substr(position + 9));
}

TEST(SensorDispatchTest, RecordsCompletedAdmissionForEachSensor) {
  FlushStageTimings();
  const auto options = test::Options(FrontendMode::kLidarOnly);
  std::vector<std::string> samples;
  SensorTimingLog log([&](std::string_view text) { samples.emplace_back(text); });
  std::vector<std::int64_t> callback_starts;
  std::vector<std::int64_t> callback_ends;
  SensorDispatcher input(options.sensor_buffer, true, [&](auto) {
    callback_starts.push_back(TimeNs(SteadyClock::now()));
    callback_ends.push_back(TimeNs(SteadyClock::now()));
    return true;
  });
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.25}));
  ASSERT_TRUE(input.Add(TimedImage{99.9, {}}));
  std::vector<std::int64_t> dispatch_starts;
  std::vector<std::int64_t> dispatch_ends;
  for (int i = 0; i < 3; ++i) {
    dispatch_starts.push_back(TimeNs(SteadyClock::now()));
    ASSERT_EQ(input.DispatchOne(), DispatchStatus::kDispatched);
    dispatch_ends.push_back(TimeNs(SteadyClock::now()));
  }
  EXPECT_EQ(input.DispatchOne(), DispatchStatus::kEmpty);
  EXPECT_TRUE(samples.empty());
  FlushStageTimings();

  ASSERT_EQ(samples.size(), 9u);
  const std::vector<std::string> sensors{"lidar", "imu", "image"};
  for (std::size_t i = 0; i < sensors.size(); ++i) {
    SCOPED_TRACE(sensors[i]);
    const auto& residence = samples[3 + 2 * i];
    const auto& admission = samples[4 + 2 * i];
    EXPECT_NE(samples[i].find("stage=" + sensors[i] + "_enqueue_wait "),
              std::string::npos);
    EXPECT_NE(residence.find("stage=" + sensors[i] + "_queue_residence "),
              std::string::npos);
    ASSERT_NE(admission.find("stage=" + sensors[i] + "_admission "),
              std::string::npos);
    EXPECT_NE(admission.find(" update_id=0 kind=none"), std::string::npos);
    const auto sampled_at = SampleTimeNs(admission);
    const auto seconds_at = admission.find(" seconds=");
    ASSERT_NE(seconds_at, std::string::npos);
    const auto seconds = std::stod(admission.substr(seconds_at + 9));
    EXPECT_GE(seconds, 0);
    const auto started_at = sampled_at - std::llround(seconds * 1e9);
    // The log rounds durations to nanoseconds; endpoint bounds allow one
    // nanosecond for that formatting without imposing a duration threshold.
    EXPECT_GE(started_at + 1, SampleTimeNs(residence));
    EXPECT_GE(started_at + 1, dispatch_starts[i]);
    EXPECT_LE(started_at, callback_starts[i] + 1);
    EXPECT_LE(SampleTimeNs(residence), callback_starts[i]);
    EXPECT_GE(sampled_at, callback_ends[i]);
    EXPECT_LE(sampled_at, dispatch_ends[i]);
  }
}

TEST(SensorDispatchTest, RecordsRejectedAdmissionAfterCallbackReturns) {
  FlushStageTimings();
  const auto options = test::Options(FrontendMode::kLidarOnly);
  std::vector<std::string> samples;
  SensorTimingLog log([&](std::string_view text) { samples.emplace_back(text); });
  bool returned = false;
  SensorDispatcher input(options.sensor_buffer, true, [&](auto) {
    EXPECT_EQ(GetStageTimingStats().recorded, 2u);
    returned = true;
    return false;
  });
  ASSERT_TRUE(input.Add(Imu{100.25}));
  ASSERT_EQ(input.DispatchOne(), DispatchStatus::kDispatched);
  EXPECT_TRUE(returned);
  EXPECT_EQ(input.GetStats()[1].pending, 0u);
  EXPECT_EQ(input.GetStats()[1].system_rejected, 1u);
  EXPECT_EQ(GetStageTimingStats().recorded, 3u);
  EXPECT_TRUE(samples.empty());
  FlushStageTimings();

  ASSERT_EQ(samples.size(), 3u);
  EXPECT_NE(samples.back().find("stage=imu_admission "), std::string::npos);
}

TEST(SensorDispatchTest, DoesNotRecordAdmissionWithoutNormalCallbackReturn) {
  FlushStageTimings();
  const auto options = test::Options(FrontendMode::kLidarOnly);
  const auto error = std::make_exception_ptr(std::runtime_error("admission"));
  std::vector<std::string> samples;
  SensorTimingLog log([&](std::string_view text) { samples.emplace_back(text); });
  int callbacks = 0;
  SensorDispatcher input(options.sensor_buffer, true, [&](auto) -> bool {
    ++callbacks;
    std::rethrow_exception(error);
  });
  EXPECT_EQ(input.DispatchOne(), DispatchStatus::kEmpty);
  EXPECT_EQ(GetStageTimingStats().recorded, 0u);
  ASSERT_TRUE(input.Add(test::Scan(100)));
  EXPECT_EQ(input.DispatchOne([](const auto&) { return true; }),
            DispatchStatus::kDeferred);
  EXPECT_EQ(callbacks, 0);
  EXPECT_EQ(GetStageTimingStats().recorded, 1u);
  try {
    input.DispatchOne();
    ADD_FAILURE() << "Expected the unchanged admission error";
  } catch (...) {
    EXPECT_EQ(std::current_exception(), error);
  }
  EXPECT_EQ(callbacks, 1);
  EXPECT_EQ(input.GetStats()[0].pending, 0u);
  EXPECT_EQ(input.GetStats()[0].system_rejected, 0u);
  EXPECT_EQ(input.DispatchOne(), DispatchStatus::kEmpty);
  EXPECT_EQ(GetStageTimingStats().recorded, 2u);
  input.Fail(error);
  EXPECT_THROW(input.DispatchOne(), std::runtime_error);
  EXPECT_EQ(GetStageTimingStats().recorded, 2u);
  FlushStageTimings();

  ASSERT_EQ(samples.size(), 2u);
  for (const auto& sample : samples) {
    EXPECT_EQ(sample.find("_admission "), std::string::npos);
  }
}

TEST(SensorDispatchTest, DisabledTimingDoesNotRecordAdmissionSamples) {
  FlushStageTimings();
  const auto options = test::Options(FrontendMode::kLidarOnly);
  std::vector<std::string> samples;
  SensorTimingLog log([&](std::string_view text) { samples.emplace_back(text); });
  SensorDispatcher input(options.sensor_buffer, false,
                         [](auto) { return false; });
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.25}));
  ASSERT_TRUE(input.Add(TimedImage{99.9, {}}));
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(input.DispatchOne(), DispatchStatus::kDispatched);
    EXPECT_EQ(input.GetStats()[i].pending, 0u);
    EXPECT_EQ(input.GetStats()[i].system_rejected, 1u);
  }
  EXPECT_EQ(GetStageTimingStats().recorded, 0u);
  FlushStageTimings();
  EXPECT_TRUE(samples.empty());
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

TEST(SensorDispatchTest, DispatchesOldestRequestedSensor) {
  const auto options = test::Options(FrontendMode::kLidarOnly);
  std::vector<double> received;
  SensorDispatcher dispatcher(
      options.sensor_buffer, false, [&](auto measurement) {
        received.push_back(std::visit(
            [](const auto& sample) { return sample.timestamp; }, measurement));
        return true;
      });
  ASSERT_TRUE(dispatcher.Add(test::Scan(100)));
  EXPECT_EQ(dispatcher.DispatchOne(Sensor::kImu, {}), DispatchStatus::kEmpty);
  ASSERT_TRUE(dispatcher.Add(Imu{100.0625}));
  ASSERT_TRUE(dispatcher.Add(TimedImage{100.125, {}}));
  ASSERT_TRUE(dispatcher.Add(Imu{100.1875}));

  EXPECT_EQ(dispatcher.DispatchOne(Sensor::kImu,
                                   [](const auto& measurement) {
                                     EXPECT_DOUBLE_EQ(
                                         std::get<Imu>(measurement).timestamp,
                                         100.0625);
                                     return true;
                                   }),
            DispatchStatus::kDeferred);
  EXPECT_EQ(dispatcher.GetStats()[1].pending, 2u);
  EXPECT_TRUE(received.empty());

  EXPECT_EQ(dispatcher.DispatchOne(Sensor::kImu, {}),
            DispatchStatus::kDispatched);
  EXPECT_EQ(dispatcher.GetStats()[1].pending, 1u);
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(dispatcher.DispatchOne(), DispatchStatus::kDispatched);
  }
  EXPECT_EQ(dispatcher.DispatchOne(), DispatchStatus::kEmpty);
  EXPECT_EQ(received, (std::vector<double>{100.0625, 100, 100.125, 100.1875}));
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
  for (const bool select_lidar : {false, true}) {
    SCOPED_TRACE(select_lidar);
    for (const bool during_check : {false, true}) {
      SCOPED_TRACE(during_check);
      DispatchGate gate;
      SensorDispatcher dispatcher(
          options.sensor_buffer, false, [&](auto measurement) {
            EXPECT_DOUBLE_EQ(std::get<LidarScan>(measurement).timestamp, 100);
            if (!during_check) gate.Pause();
            return true;
          });
      if (select_lidar) ASSERT_TRUE(dispatcher.Add(TimedImage{99.875, {}}));
      ASSERT_TRUE(dispatcher.Add(test::Scan(100)));
      ASSERT_TRUE(dispatcher.Add(TimedImage{100.0625, {}}));
      auto consumer = std::async(std::launch::async, [&] {
        const auto check = [&](const auto&) {
          if (during_check) gate.Pause();
          return false;
        };
        return select_lidar ? dispatcher.DispatchOne(Sensor::kLidar, check)
                            : dispatcher.DispatchOne(check);
      });
      const bool entered = gate.Wait();
      auto producer = std::async(std::launch::async, [&] {
        // During delivery, the scan has already freed its slot.
        return during_check ? dispatcher.Add(Imu{100.125})
                            : dispatcher.Add(test::Scan(101));
      });
      const auto enqueued = producer.wait_for(kTimeout / 2);
      gate.Release();

      EXPECT_TRUE(entered);
      EXPECT_EQ(enqueued, std::future_status::ready);
      EXPECT_TRUE(producer.get());
      EXPECT_EQ(consumer.get(), DispatchStatus::kDispatched);
      EXPECT_EQ(dispatcher.GetStats()[0].pending, during_check ? 0u : 1u);
    }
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
  ASSERT_TRUE(input.Add(TimedImage{99.875, {}}));
  ASSERT_TRUE(input.Add(test::Scan(100)));
  ASSERT_TRUE(input.Add(Imu{100.0625}));
  DispatchGate gate;
  auto consumer = std::async(std::launch::async, [&] {
    return input.DispatchOne(Sensor::kLidar, [&](const auto&) {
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

TEST_F(SensorDispatcherTest, ImuBehindBlockedLidarCompletesLio) {
  options_.frontend.imu.enabled = true;
  options_.sensor_buffer.max_lidar_scans = 1;
  const Imu first_imu{100.03125, Eigen::Vector3d::Zero(), {0, 0, -9.81}};
  const Imu covering_imu{100.15625, Eigen::Vector3d::Zero(), {0, 0, -9.81}};
  for (const bool have_imu : {false, true}) {
    SCOPED_TRACE(have_imu);
    for (const bool lidar_first : {false, true}) {
      SCOPED_TRACE(lidar_first);
      LivoSystem system(options_);
      ASSERT_TRUE(system.Enqueue(test::Scan(100)));
      if (have_imu) ASSERT_TRUE(system.Enqueue(first_imu));
      ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kWaiting);
      EXPECT_EQ(system.GetSlamStatus().wait_reason,
                have_imu ? SyncWaitReason::kImuCoverage : SyncWaitReason::kImu);

      if (lidar_first) ASSERT_TRUE(system.Enqueue(test::Scan(100.25)));
      if (!have_imu) ASSERT_TRUE(system.Enqueue(first_imu));
      ASSERT_TRUE(system.Enqueue(covering_imu));
      if (!lidar_first) ASSERT_TRUE(system.Enqueue(test::Scan(100.25)));

      int updates = 0;
      SensorStep progress{SyncStatus::kWaiting, true};
      for (int i = 0; i < 5 && progress.needs_sensor_step; ++i) {
        ASSERT_NO_THROW(progress = system.ProcessSensors({}));
        if (progress.sync_status == SyncStatus::kReady) ++updates;
      }
      EXPECT_EQ(updates, 1);
      EXPECT_FALSE(progress.needs_sensor_step);
      EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
      EXPECT_FALSE(system.GetSlamStatus().failed);
    }
  }
}

TEST_F(SensorDispatcherTest, ImageBehindBlockedLidarCompletesLivo) {
  options_.frontend.imu.enabled = options_.image_enabled = true;
  const cv::Mat image(512, 512, CV_8UC3, cv::Scalar(1, 2, 3));
  for (const bool lidar_first : {false, true}) {
    SCOPED_TRACE(lidar_first);
    LivoSystem system(options_);
    ASSERT_TRUE(system.Enqueue(test::Scan(100)));
    ASSERT_TRUE(
        system.Enqueue(Imu{100.1875, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kWaiting);
    for (int i = 1; i <= 30; ++i) {
      ASSERT_TRUE(system.Enqueue(test::Scan(100 + 0.1 * i)));
      ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kWaiting);
    }
    EXPECT_EQ(system.GetSlamStatus().wait_reason, SyncWaitReason::kImage);

    if (lidar_first) ASSERT_TRUE(system.Enqueue(test::Scan(103.1)));
    ASSERT_TRUE(system.Enqueue(TimedImage{100.125, image}));
    if (!lidar_first) ASSERT_TRUE(system.Enqueue(test::Scan(103.1)));

    int updates = 0;
    SensorStep progress{SyncStatus::kWaiting, true};
    for (int i = 0; i < 5 && progress.needs_sensor_step; ++i) {
      ASSERT_NO_THROW(progress = system.ProcessSensors({}));
      if (progress.sync_status == SyncStatus::kReady) ++updates;
    }
    EXPECT_EQ(updates, 2);
    EXPECT_FALSE(progress.needs_sensor_step);
    EXPECT_EQ(system.GetSensorBufferCounts().lidar, 30u);
    EXPECT_EQ(system.GetSensorBufferCounts().image, 0u);
    EXPECT_FALSE(system.GetSlamStatus().failed);
  }
}

TEST_F(SensorDispatcherTest, DriverFixPreservesLidarImuOrderWhenBlocked) {
  options_.frontend.imu.enabled = options_.driver_fix = true;
  options_.sensor_buffer.max_lidar_scans = 1;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kWaiting);
  ASSERT_TRUE(system.Enqueue(test::Scan(100.25)));
  ASSERT_TRUE(
      system.Enqueue(Imu{100.03125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(
      system.Enqueue(Imu{100.15625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));

  EXPECT_THROW(system.ProcessSensors({}), std::overflow_error);
  EXPECT_EQ(system.GetSensorQueueStats()[1].pending, 2u);
  EXPECT_EQ(system.GetSensorBufferCounts().imu, 0u);
  EXPECT_THROW(system.RethrowFailure(), std::overflow_error);
}

TEST_F(SensorDispatcherTest, MissingImuLeavesLidarOverflowTerminal) {
  options_.frontend.imu.enabled = true;
  options_.sensor_buffer.max_lidar_scans = 1;
  LivoSystem system(options_);
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kWaiting);
  ASSERT_TRUE(system.Enqueue(test::Scan(100.25)));

  EXPECT_THROW(system.ProcessSensors({}), std::overflow_error);
  EXPECT_THROW(system.RethrowFailure(), std::overflow_error);
}

TEST_F(SensorDispatcherTest, AdmitsImuWhenPropagationCanBeTrimmed) {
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
  EXPECT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
  EXPECT_FALSE(system.HasPendingInput());
  EXPECT_EQ(system.GetSensorBufferCounts().propagation_imu, 2u);
}

TEST_F(SensorDispatcherTest, CoveringImuReclaimsPropagationSpace) {
  options_.frontend.imu.enabled = true;
  options_.propagate_imu = true;
  options_.sensor_buffer.max_lidar_scans = 1;
  options_.sensor_buffer.max_imu_samples = 3;
  options_.sensor_buffer.max_span_s = 0.5;
  for (const bool drain : {false, true}) {
    SCOPED_TRACE(drain);
    LivoSystem system(options_);
    for (const double timestamp : {100.0, 101.0}) {
      ASSERT_TRUE(system.Enqueue(test::Scan(timestamp)));
      if (timestamp == 101.0) {
        ASSERT_TRUE(system.Enqueue(
            Imu{100.75, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
      }
      for (const double offset : {0.0625, 0.125}) {
        ASSERT_TRUE(system.Enqueue(
            Imu{timestamp + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
      }
      ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);
    }
    ASSERT_EQ(system.GetSensorBufferCounts().propagation_imu, 3u);

    ASSERT_TRUE(system.AddLidar(test::Scan(101.25)));
    ASSERT_TRUE(system.Enqueue(test::Scan(101.5)));
    ASSERT_TRUE(
        system.Enqueue(Imu{101.375, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));

    std::vector<double> estimates;
    const auto collect = [&](const auto& result, const auto&, double) {
      estimates.push_back(result.timestamp);
    };
    if (drain) {
      ASSERT_NO_THROW(system.DrainSensors(collect));
    } else {
      SensorStep progress{SyncStatus::kWaiting, true};
      for (int i = 0; i < 4 && progress.needs_sensor_step; ++i) {
        ASSERT_NO_THROW(progress = system.ProcessSensors(collect));
      }
      EXPECT_FALSE(progress.needs_sensor_step);
    }
    EXPECT_EQ(estimates, std::vector<double>{101.375});
    EXPECT_EQ(system.GetSensorBufferCounts().propagation_imu, 2u);
    EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
    EXPECT_FALSE(system.GetSlamStatus().failed);
  }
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
