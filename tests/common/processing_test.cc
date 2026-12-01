#include "livo_atlas/ros_common/processing.h"

#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

#include "core/fixtures.h"
#include "pose_graph/pose_graph_fixtures.h"

namespace livo_atlas::ros_detail {
namespace {

constexpr auto kTimeout = std::chrono::seconds(5);

class Signal {
 public:
  void Advance() {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      ++count_;
    }
    condition_.notify_one();
  }

  bool WaitFor(std::size_t count) {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, kTimeout, [&] { return count_ >= count; });
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  std::size_t count_ = 0;
};

class ProcessingThread {
 public:
  ProcessingThread(LivoSystem& system, ProcessingEvents& events,
                   const ProcessingCallbacks& callbacks,
                   bool use_steady_imu_clock = false)
      : events_(events),
        finished_(completion_.get_future()),
        thread_([this, &system, &callbacks, use_steady_imu_clock] {
          try {
            RunProcessing(system, events_, callbacks, use_steady_imu_clock);
            completion_.set_value();
          } catch (...) {
            completion_.set_exception(std::current_exception());
          }
        }) {}

  ~ProcessingThread() {
    if (thread_.joinable()) {
      events_.Stop();
      thread_.join();
    }
  }

  bool WaitForExit(std::chrono::steady_clock::duration timeout = kTimeout) {
    return finished_.wait_for(timeout) == std::future_status::ready;
  }

  void Join() {
    thread_.join();
    finished_.get();
  }

 private:
  ProcessingEvents& events_;
  std::promise<void> completion_;
  std::future<void> finished_;
  std::thread thread_;
};

class ProcessingTest : public testing::Test {
 protected:
  void TearDown() override {
    std::filesystem::remove_all(options_.exporter.directory);
  }

  void ExpectPropagation(bool use_steady_imu_clock) {
    options_.frontend.imu.enabled = true;
    options_.propagate_imu = true;
    LivoSystem system(options_);
    ASSERT_TRUE(system.AddLidar(test::Scan(100)));
    ASSERT_TRUE(system.AddImu(StationaryImu(100.0625)));
    ASSERT_TRUE(system.AddImu(StationaryImu(100.125)));
    ASSERT_EQ(
        system.ProcessSensors({}).sync_status,
        SyncStatus::kReady);
    ASSERT_TRUE(system.AddLidar(test::Scan(101)));
    ASSERT_TRUE(system.AddImu(StationaryImu(101.0625)));
    ASSERT_TRUE(system.AddImu(StationaryImu(101.125)));
    ASSERT_EQ(
        system.ProcessSensors({}).sync_status,
        SyncStatus::kReady);
    ASSERT_TRUE(system.AddImu(StationaryImu(101.25)));

    // Queue a scan without a sensor notification to isolate propagation.
    ASSERT_TRUE(system.Enqueue(test::Scan(101.125)));
    ProcessingEvents events;
    Signal published;
    double timestamp = 0;
    ProcessingCallbacks callbacks;
    callbacks.on_imu_propagation = [&](const PropagationResult& result) {
      timestamp = result.timestamp;
      published.Advance();
    };
    ProcessingThread owner(system, events, callbacks, use_steady_imu_clock);
    if (!use_steady_imu_clock) {
      events.Notify(ProcessingEvent::kImuPropagationDue);
    }

    ASSERT_TRUE(published.WaitFor(1));
    events.Stop();
    ASSERT_TRUE(owner.WaitForExit());
    EXPECT_NO_THROW(owner.Join());
    EXPECT_DOUBLE_EQ(timestamp, 101.25);
    EXPECT_TRUE(system.HasPendingInput());
  }

  static Imu StationaryImu(double timestamp) {
    return {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}};
  }

  SystemOptions options_ = test::Options(FrontendMode::kLidarOnly);
};

TEST_F(ProcessingTest, KeepsWorkPostedBeforeWaitAndDuringUpdate) {
  options_.frontend.imu.enabled = true;
  options_.propagate_imu = true;
  ProcessingEvents events;
  LivoSystem system(options_, {},
                    [&] { events.Notify(ProcessingEvent::kSensorReady); });
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  ASSERT_TRUE(system.AddImu(StationaryImu(100.0625)));
  ASSERT_TRUE(system.AddImu(StationaryImu(100.125)));
  ASSERT_EQ(system.ProcessSensors({}).sync_status, SyncStatus::kReady);

  Signal started_update;
  Signal release_update;
  Signal published_imu;
  double timestamp = 0;
  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const auto&, const auto&, double) {
    started_update.Advance();
    EXPECT_TRUE(release_update.WaitFor(1));
  };
  callbacks.on_imu_propagation = [&](const auto& result) {
    timestamp = result.timestamp;
    published_imu.Advance();
  };

  ASSERT_TRUE(system.Enqueue(test::Scan(101)));
  ASSERT_TRUE(system.Enqueue(StationaryImu(101.0625)));
  ASSERT_TRUE(system.Enqueue(StationaryImu(101.125)));
  ProcessingThread owner(system, events, callbacks);
  ASSERT_TRUE(started_update.WaitFor(1));
  const bool accepted = system.Enqueue(StationaryImu(101.25));
  events.Notify(ProcessingEvent::kImuPropagationDue);
  release_update.Advance();
  ASSERT_TRUE(accepted);
  ASSERT_TRUE(published_imu.WaitFor(1));

  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_NO_THROW(owner.Join());
  EXPECT_DOUBLE_EQ(timestamp, 101.25);
}

TEST_F(ProcessingTest,
       ProcessesAllQueuedBatchesWithoutAnotherNotification) {
  LivoSystem system(options_);
  ProcessingEvents events;
  Signal updates;
  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const auto&, const auto&, double) {
    updates.Advance();
  };
  for (int scan = 0; scan < 40; ++scan) {
    ASSERT_TRUE(system.Enqueue(test::Scan(100 + scan * 0.05)));
  }
  events.Notify(ProcessingEvent::kSensorReady);
  ProcessingThread owner(system, events, callbacks);
  ASSERT_TRUE(updates.WaitFor(40));

  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_NO_THROW(owner.Join());
  EXPECT_FALSE(system.HasPendingInput());
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
}

TEST_F(ProcessingTest, DeliversBackendCommitAfterTheLastScan) {
  options_.keyframes.enabled = options_.submaps.enabled = true;
  options_.submap_mode = SubmapMode::kOnline;
  ProcessingEvents events;
  Signal committed;
  LivoSystem system(options_,
                    [&] { events.Notify(ProcessingEvent::kBackendReady); });
  system.SetOnlineSubmapDeltaCallback([&](const auto& delta) {
    if (delta.keyframe) committed.Advance();
  });

  // Both kinds of pending input must wait for a sensor event.
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  ASSERT_EQ(system.Update({}), SyncStatus::kReady);
  ASSERT_TRUE(system.AddLidar(test::Scan(101)));
  ASSERT_TRUE(system.Enqueue(test::Scan(102)));
  std::size_t frontend_updates = 0;
  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const auto&, const auto&, double) {
    ++frontend_updates;
  };
  ProcessingThread owner(system, events, callbacks);
  ASSERT_TRUE(committed.WaitFor(1));

  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_NO_THROW(owner.Join());
  EXPECT_EQ(system.GetKeyframeReadView().frame_count(), 1u);
  EXPECT_EQ(frontend_updates, 0u);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  ASSERT_TRUE(system.HasPendingInput());

  EXPECT_EQ(
      system.ProcessSensors(callbacks.on_frontend_result).sync_status,
      SyncStatus::kReady);
  EXPECT_EQ(
      system.ProcessSensors(callbacks.on_frontend_result).sync_status,
      SyncStatus::kReady);
  EXPECT_EQ(frontend_updates, 2u);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  EXPECT_FALSE(system.HasPendingInput());
}

TEST_F(ProcessingTest, ProducerFailurePrecedesUpdateDelivery) {
  options_.keyframes.enabled = options_.submaps.enabled = true;
  options_.submap_mode = SubmapMode::kOnline;
  Signal backend_ready;
  LivoSystem system(options_, [&] { backend_ready.Advance(); });
  int delivered = 0;
  system.SetOnlineSubmapDeltaCallback(
      [&](const auto&) { ++delivered; });
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  ASSERT_EQ(system.Update({}), SyncStatus::kReady);
  ASSERT_TRUE(backend_ready.WaitFor(1));
  ASSERT_EQ(system.GetKeyframeReadView().frame_count(), 0u);

  system.FailInput(std::make_exception_ptr(std::runtime_error("input failed")));
  EXPECT_THROW(system.Update({}), std::runtime_error);
  EXPECT_EQ(delivered, 0);
  EXPECT_EQ(system.GetKeyframeReadView().frame_count(), 0u);
}

TEST_F(ProcessingTest, AppliesBackendCommitBeforeDispatchWhenBothReady) {
  options_.keyframes.enabled = options_.submaps.enabled = true;
  options_.submap_mode = SubmapMode::kOnline;
  ProcessingEvents events;
  Signal backend_ready;
  LivoSystem system(
      options_,
      [&] {
        events.Notify(ProcessingEvent::kBackendReady);
        backend_ready.Advance();
      },
      [&] { events.Notify(ProcessingEvent::kSensorReady); });
  std::size_t first_commits = 0;
  bool input_pending_at_commit = false;
  system.SetOnlineSubmapDeltaCallback([&](const auto& delta) {
    if (delta.keyframe && delta.keyframe->id == 0) {
      ++first_commits;
      input_pending_at_commit = system.HasPendingInput();
    }
  });
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  ASSERT_EQ(system.Update({}), SyncStatus::kReady);
  ASSERT_TRUE(backend_ready.WaitFor(1));

  Signal updated;
  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const auto&, const auto&, double) {
    updated.Advance();
  };
  ASSERT_TRUE(system.Enqueue(test::Scan(101)));
  ProcessingThread owner(system, events, callbacks);
  ASSERT_TRUE(updated.WaitFor(1));

  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_NO_THROW(owner.Join());
  EXPECT_TRUE(input_pending_at_commit);
  EXPECT_EQ(first_commits, 1u);
}

TEST_F(ProcessingTest, LoopCommitWakesIdleOwnerWithoutSensorInput) {
  options_ = loop_test::OnlineOptions();
  options_.loop_closure = loop_test::NearbyOptions();
  ProcessingEvents events;
  Signal pose_changed;
  LivoSystem system(options_,
                    [&] { events.Notify(ProcessingEvent::kBackendReady); });
  system.SetOnlineSubmapDeltaCallback([&](const auto& delta) {
    if (!delta.pose_changes.empty()) pose_changed.Advance();
  });

  const auto cloud = loop_test::DenseCloud();
  for (std::uint64_t id = 0; id < 4; ++id) {
    PoseGraphTestPeer::Enqueue(system, loop_test::DenseFrame(id, cloud));
  }
  // From here the processing thread has only notifications from the pose graph.
  const ProcessingCallbacks callbacks;
  ProcessingThread owner(system, events, callbacks);
  ASSERT_TRUE(pose_changed.WaitFor(1));
  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  owner.Join();

  EXPECT_EQ(system.GetPoseFrontier().version, 1u);
  EXPECT_FALSE(system.HasPendingInput());
  system.Finish();
  EXPECT_EQ(system.GetLoopStats()->accepted, 1u);
}

TEST_F(ProcessingTest, OutputDeadlineLeavesReadySensorsUntouched) {
  LivoSystem system(options_);
  ProcessingEvents events;
  ASSERT_TRUE(system.Enqueue(test::Scan(100)));
  Signal output_polls;
  std::size_t frontend_updates = 0;
  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const auto&, const auto&, double) {
    ++frontend_updates;
  };
  callbacks.poll_outputs = [&] { output_polls.Advance(); };
  ProcessingThread owner(system, events, callbacks);
  ASSERT_TRUE(output_polls.WaitFor(2));

  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_NO_THROW(owner.Join());
  EXPECT_EQ(frontend_updates, 0u);
  EXPECT_TRUE(system.HasPendingInput());
}

TEST_F(ProcessingTest, ImuEventPropagatesWithoutConsumingSensors) {
  ExpectPropagation(/*use_steady_imu_clock=*/false);
}

TEST_F(ProcessingTest, SteadyImuDeadlinePropagatesWithoutConsumingSensors) {
  ExpectPropagation(/*use_steady_imu_clock=*/true);
}

TEST_F(ProcessingTest, CallbackFailureWakesOwnerWithoutAQueuedSample) {
  ProcessingEvents events;
  LivoSystem system(options_, {},
                    [&] { events.Notify(ProcessingEvent::kSensorReady); });
  const ProcessingCallbacks callbacks;
  ProcessingThread owner(system, events, callbacks);
  system.FailInput(
      std::make_exception_ptr(std::runtime_error("callback failed")));

  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_THROW(owner.Join(), std::runtime_error);
}

TEST_F(ProcessingTest, StopReleasesIdleOwner) {
  LivoSystem system(options_);
  ProcessingEvents events;
  const ProcessingCallbacks callbacks;
  ProcessingThread owner(system, events, callbacks);

  EXPECT_FALSE(owner.WaitForExit(std::chrono::milliseconds(20)));
  events.Stop();
  ASSERT_TRUE(owner.WaitForExit());
  EXPECT_NO_THROW(owner.Join());
}

}  // namespace
}  // namespace livo_atlas::ros_detail
