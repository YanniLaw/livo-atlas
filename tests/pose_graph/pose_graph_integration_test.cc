#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/core/map_view.h"
#include "livo_atlas/loop_closure/loop_closure.h"
#include "livo_atlas/pose_graph/pose_graph.h"
#include "pose_graph/pose_graph_fixtures.h"

namespace livo_atlas {

void PoseGraphTestPeer::SetLoopRunner(
    LivoSystem& system,
    std::function<LoopAdmissionResult(const LoopTask&)> runner) {
  system.pose_graph_->runner_for_testing_ = std::move(runner);
}

void PoseGraphTestPeer::BlockPendingQueryWrite(LivoSystem& system) {
  ASSERT_TRUE(system.pose_graph_);
  auto& graph = *system.pose_graph_;
  const std::lock_guard<std::mutex> lock(graph.mutex_);
  ASSERT_TRUE(graph.awaiting_commit_ack_);
  ASSERT_TRUE(graph.query_report_);
  ASSERT_TRUE(graph.query_report_->result);
  ASSERT_EQ(graph.query_report_->disposition, LoopDisposition::kAccepted);
  // The worker cannot write this report until the owner acknowledges the
  // publication. Earlier completed tasks can give this commit any task ID.
  const auto task_id = graph.query_report_->result->task.task_id;
  std::filesystem::create_directory(
      system.GetKeyframeReadView().directory() / "loop_closure/queries" /
      (".pending-" + std::to_string(task_id) + ".yml"));
}

namespace {
namespace fs = std::filesystem;

class PoseDeliveryLog : public google::LogSink {
 public:
  PoseDeliveryLog() { google::AddLogSink(this); }

  ~PoseDeliveryLog() override { google::RemoveLogSink(this); }

  void send(google::LogSeverity, const char*, const char*, int,
            const std::tm*, const char* message,
            std::size_t message_len) override {
    std::string text(message, message_len);
    if (text.find("stage=loop_pose_") == std::string::npos) return;
    std::lock_guard<std::mutex> lock(mutex_);
    records_.push_back(std::move(text));
  }

  std::size_t Count(const char* stage) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto token = std::string("stage=") + stage + " seconds=";
    return std::count_if(records_.begin(), records_.end(),
                         [&](const auto& text) {
                           return text.find(token) != std::string::npos;
                         });
  }

 private:
  mutable std::mutex mutex_;
  std::vector<std::string> records_;
};

class Gate {
 public:
  bool Enter(const LoopTask& task) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (entered_) return true;
    entered_ = true;
    frontier_ = task.input.poses.frame_count;
    condition_.notify_all();
    return condition_.wait_for(lock, std::chrono::seconds(5),
                               [&] { return released_; });
  }

  bool Wait() {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, std::chrono::seconds(5),
                               [&] { return entered_; });
  }

  void Release() {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    condition_.notify_all();
  }

  std::uint64_t frontier() const { return frontier_; }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  bool entered_ = false, released_ = false;
  std::uint64_t frontier_ = 0;
};

struct ReleaseOnExit {
  Gate& gate;

  ~ReleaseOnExit() { gate.Release(); }
};

class PoseGraphIntegrationTest : public testing::Test {
 protected:
  void SetUp() override {
    options_ = loop_test::OnlineOptions();
    cloud_ = loop_test::DenseCloud();
  }

  void TearDown() override {
    system_.reset();
    fs::remove_all(options_.exporter.directory);
  }

  void Append(std::uint64_t first, std::uint64_t end) {
    Enqueue(first, end);
    PoseGraphTestPeer::FlushKeyframes(*system_);
  }

  void Enqueue(std::uint64_t first, std::uint64_t end) {
    for (auto id = first; id < end; ++id)
      PoseGraphTestPeer::Enqueue(*system_, loop_test::DenseFrame(id, cloud_));
  }

  void Start(LoopAdmissionOptions loop = loop_test::NearbyOptions(),
             std::function<void()> on_ready = {}) {
    options_.loop_closure = std::move(loop);
    system_ = std::make_unique<LivoSystem>(options_, std::move(on_ready));
  }

  fs::path Dataset() { return options_.exporter.directory / "keyframes"; }

  SystemOptions options_;
  PointCloud::ConstPtr cloud_;
  std::unique_ptr<LivoSystem> system_;
};

class BackendWake {
 public:
  void Notify() {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      ++count_;
    }
    condition_.notify_one();
  }

  bool WaitFor(int count) {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, std::chrono::seconds(5),
                               [&] { return count_ >= count; });
  }

 private:
  std::mutex mutex_;
  std::condition_variable condition_;
  int count_ = 0;
};

TEST_F(PoseGraphIntegrationTest, BackendNotifiesUntilEachCommitIsAcknowledged) {
  auto wake = std::make_shared<BackendWake>();
  auto options = options_;
  options.exporter.directory /= "notifier";
  system_ =
      std::make_unique<LivoSystem>(options, [wake] { wake->Notify(); });
  Enqueue(0, 2);

  for (int count = 1; count <= 2; ++count) {
    ASSERT_TRUE(wake->WaitFor(count));
    EXPECT_NO_THROW(system_->RethrowFailure());
    const auto status = system_->GetSlamStatus();
    EXPECT_EQ(status.loop_state, LoopState::kDisabled);
    ASSERT_TRUE(status.pose_frontier);
    EXPECT_EQ(status.pose_frontier->frame_count, count - 1);
    EXPECT_EQ(status.pending_keyframes, 2 - count);
    if (count == 1) {
      EXPECT_GT(status.oldest_backend_wait,
                std::chrono::steady_clock::duration::zero());
    } else {
      EXPECT_EQ(status.oldest_backend_wait,
                std::chrono::steady_clock::duration::zero());
    }
    EXPECT_EQ(system_->GetKeyframeReadView().frame_count(),
              static_cast<std::uint64_t>(count - 1));
    EXPECT_NO_THROW(system_->HandleBackendReady());
    EXPECT_EQ(system_->GetKeyframeReadView().frame_count(),
              static_cast<std::uint64_t>(count));
  }
  system_->Finish();
  EXPECT_TRUE(system_->IsFinished());
}

TEST_F(PoseGraphIntegrationTest, BackendFailureNotifiesWithoutSensorInput) {
  auto wake = std::make_shared<BackendWake>();
  auto options = options_;
  options.geometry.enabled = true;
  options.exporter.directory /= "notifier";
  system_ = std::make_unique<LivoSystem>(options, [wake] { wake->Notify(); });
  const auto pending =
      system_->GetKeyframeReadView().directory() / "frames/.pending-0";
  ASSERT_TRUE(static_cast<bool>(std::ofstream(pending)));
  Enqueue(0, 1);

  ASSERT_TRUE(wake->WaitFor(1));
  EXPECT_TRUE(system_->GetSlamStatus().failed);
  EXPECT_EQ(system_->GetSlamStatus().loop_state, LoopState::kFailed);
  EXPECT_THROW(system_->CaptureMapView(), std::runtime_error);
  EXPECT_THROW(system_->HandleBackendReady(), std::runtime_error);
  EXPECT_THROW(system_->RethrowFailure(), std::runtime_error);
  EXPECT_THROW(system_->Update({}), std::runtime_error);
  EXPECT_EQ(system_->GetKeyframeReadView().frame_count(), 0u);
  EXPECT_THROW(system_->Finish(), std::runtime_error);
}

TEST_F(PoseGraphIntegrationTest, LatestOnlyButCompleteMetadata) {
  const auto gate = std::make_shared<Gate>();
  const auto options = loop_test::NearbyOptions();
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(*system_, [gate, options](const auto& task) {
    gate->Enter(task);
    return LoopClosure(options).Run(task);
  });
  ReleaseOnExit release{*gate};
  Append(0, 4);
  ASSERT_TRUE(gate->Wait());
  EXPECT_EQ(gate->frontier(), 4u);
  Enqueue(4, 8);
  gate->Release();
  system_->Finish();
  EXPECT_GE(system_->GetPoseSnapshot()->version, 1u);
  EXPECT_EQ(system_->GetPoseSnapshot()->frame_count, 8u);
  const auto stats = *system_->GetLoopStats();
  EXPECT_EQ(stats.frame_count, 8u);
  EXPECT_EQ(stats.peak_pending, 1u);
  EXPECT_EQ(stats.peak_work_payloads, 1u);
  EXPECT_GT(stats.skipped, 0u);
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}

TEST_F(PoseGraphIntegrationTest, MapReadSpansLoopCommit) {
  options_.geometry.enabled = true;
  options_.num_background_threads = 2;
  const auto gate = std::make_shared<Gate>();
  const auto options = loop_test::NearbyOptions();
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(*system_, [gate, options](const auto& task) {
    gate->Enter(task);
    return LoopClosure(options).Run(task);
  });
  ReleaseOnExit release{*gate};
  Append(0, 4);
  ASSERT_TRUE(gate->Wait());

  const auto first = system_->CaptureMapView();
  ASSERT_EQ(first->keyframes.frame_count(), 4u);
  ASSERT_EQ(first->poses->version, 0u);
  Append(4, 5);
  const auto appended = system_->CaptureMapView();
  EXPECT_EQ(appended->poses->version, first->poses->version);
  EXPECT_EQ(appended->keyframes.frame_count(), 5u);

  gate->Release();
  system_->Finish();
  const auto optimized = system_->CaptureMapView();
  ASSERT_GT(optimized->poses->version, first->poses->version);
  EXPECT_EQ(optimized->poses->frame_count, 5u);

  constexpr std::uint64_t kSubmapId = 3;
  const auto old_submap = std::async(std::launch::async, [first] {
                            MapReader reader(first, {});
                            return reader.ReadSubmap(kSubmapId);
                          }).get();
  EXPECT_EQ(old_submap.pose_version, first->poses->version);
  EXPECT_EQ(old_submap.frame_count, first->poses->frame_count);
  EXPECT_EQ(old_submap.membership.membership_revision,
            first->submaps.at(kSubmapId).membership_revision);
  const auto anchor = old_submap.membership.primary.anchor_keyframe_id;
  EXPECT_TRUE(old_submap.parent_from_submap.translation.isApprox(
      first->poses->poses.at(anchor).parent_from_body().translation, 1e-9));
  EXPECT_EQ(old_submap.data->input_point_count, cloud_->size());
}

TEST_F(PoseGraphIntegrationTest, PoseDeliveryTimingFollowsOwnerCallbacks) {
  FlushStageTimings();
  for (const bool enabled : {false, true}) {
    auto config = options_;
    config.exporter.directory /= enabled ? "timed" : "untimed";
    config.stage_timing = enabled;
    PoseDeliveryLog log;
    config.loop_closure = loop_test::NearbyOptions();
    config.loop_closure->max_loops = 1;
    LivoSystem system(config);
    bool delivered = false;
    system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
      if (!update.pose_changes.empty()) {
        delivered = true;
        // The owner has applied the pose, but has not acknowledged it yet.
        EXPECT_EQ(system.GetPoseFrontier().version, 1u);
        EXPECT_EQ(log.Count("loop_pose_delivery_latency"), 0u);
        EXPECT_EQ(log.Count("loop_pose_publication_wait"), 0u);
      }
    });
    for (std::uint64_t id = 0; id < 4; ++id)
      PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
    system.Finish();
    FlushStageTimings();
    ASSERT_TRUE(delivered);
    ASSERT_EQ(system.GetLoopStats()->accepted, 1u);
    // Ordinary keyframe and seal publications must not reuse the timestamp.
    EXPECT_EQ(log.Count("loop_pose_delivery_latency"), enabled ? 1u : 0u);
    EXPECT_EQ(log.Count("loop_pose_publication_wait"), enabled ? 1u : 0u);
  }
}

TEST_F(PoseGraphIntegrationTest, RejectedQueriesHaveNoPoseDeliveryTiming) {
  FlushStageTimings();
  auto config = options_;
  config.exporter.directory /= "rejected";
  config.stage_timing = true;
  PoseDeliveryLog log;
  config.loop_closure = loop_test::NearbyOptions();
  config.loop_closure->search.min_submap_gap = 100;
  LivoSystem system(config);
  for (std::uint64_t id = 0; id < 4; ++id)
    PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
  system.Finish();
  FlushStageTimings();
  EXPECT_GT(system.GetLoopStats()->rejected, 0u);
  EXPECT_EQ(system.GetLoopStats()->accepted, 0u);
  EXPECT_EQ(log.Count("loop_pose_delivery_latency"), 0u);
  EXPECT_EQ(log.Count("loop_pose_publication_wait"), 0u);
}

TEST_F(PoseGraphIntegrationTest,
       FailedOwnerCallbackHasNoSuccessfulDeliveryTiming) {
  FlushStageTimings();
  auto config = options_;
  config.exporter.directory /= "failed-delivery";
  config.stage_timing = true;
  PoseDeliveryLog log;
  config.loop_closure = loop_test::NearbyOptions();
  LivoSystem system(config);
  system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
    if (!update.pose_changes.empty())
      throw std::runtime_error("Failed pose delivery");
  });
  for (std::uint64_t id = 0; id < 4; ++id)
    PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
  EXPECT_THROW(system.Finish(), std::runtime_error);
  // The callback failure stops the backend before it returns to the owner.
  FlushStageTimings();
  EXPECT_EQ(system.GetPoseFrontier().version, 1u);
  EXPECT_EQ(log.Count("loop_pose_delivery_latency"), 0u);
  EXPECT_EQ(log.Count("loop_pose_publication_wait"), 0u);
}

TEST_F(PoseGraphIntegrationTest, ExternalPoseUpdatesHaveNoLoopDeliveryTiming) {
  FlushStageTimings();
  auto config = options_;
  config.exporter.directory /= "external-pose";
  config.stage_timing = true;
  PoseDeliveryLog log;
  LivoSystem system(config);
  for (std::uint64_t id = 0; id < 4; ++id)
    PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
  const auto poses = system.GetPoseSnapshot();
  PoseUpdate update{poses->version, poses->frame_count, poses->poses};
  for (auto& pose : update.poses) pose.map_from_body.translation.x() += 1;
  system.ApplyPoseUpdate(update);
  system.Finish();
  FlushStageTimings();
  EXPECT_EQ(system.GetPoseFrontier().version, 1u);
  EXPECT_EQ(log.Count("loop_pose_delivery_latency"), 0u);
  EXPECT_EQ(log.Count("loop_pose_publication_wait"), 0u);
}

TEST_F(PoseGraphIntegrationTest, FullQueueCanDeliverAResultAndSealInput) {
  const auto gate = std::make_shared<Gate>();
  ReleaseOnExit release{*gate};
  auto options = loop_test::NearbyOptions();
  options.max_pending_keyframes = 4;
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(*system_, [gate, options](const auto& task) {
    gate->Enter(task);
    return LoopClosure(options).Run(task);
  });
  Append(0, 4);
  EXPECT_EQ(system_->Update({}), SyncStatus::kWaiting);
  ASSERT_TRUE(gate->Wait());
  EXPECT_EQ(gate->frontier(), 4u);
  Enqueue(4, 8);
  EXPECT_EQ(system_->Update({}), SyncStatus::kWaiting);
  EXPECT_EQ(system_->GetLoopStats()->peak_queued_keyframes, 4u);
  gate->Release();
  system_->SealInput();
  system_->Finish();

  EXPECT_EQ(system_->GetLoopStats()->frame_count, 8u);
  EXPECT_GT(system_->GetLoopStats()->accepted, 0u);
  EXPECT_GT(system_->GetLoopStats()->skipped, 0u);
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}

TEST_F(PoseGraphIntegrationTest, OverflowPreservesOnlyTheCommittedPrefix) {
  const auto gate = std::make_shared<Gate>();
  ReleaseOnExit release{*gate};
  auto options = loop_test::NearbyOptions();
  options.max_pending_keyframes = 4;
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(*system_, [gate, options](const auto& task) {
    gate->Enter(task);
    return LoopClosure(options).Run(task);
  });
  Append(0, 4);
  EXPECT_EQ(system_->Update({}), SyncStatus::kWaiting);
  ASSERT_TRUE(gate->Wait());
  Enqueue(4, 8);
  EXPECT_THROW(Enqueue(8, 9), std::overflow_error);
  EXPECT_EQ(system_->GetKeyframeReadView().frame_count(), 4u);
  EXPECT_EQ(system_->GetPoseFrontier().frame_count, 4u);
  EXPECT_FALSE(fs::exists(Dataset() / "frames/4"));
  EXPECT_FALSE(fs::exists(Dataset() / "frames/8"));
  EXPECT_THROW(system_->Update({}), std::overflow_error);
  gate->Release();
  EXPECT_THROW(system_->Finish(), std::overflow_error);

  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kIncomplete)
      << testing::PrintToString(report.issues);
  EXPECT_EQ(report.committed_version, 0u);
}

TEST_F(PoseGraphIntegrationTest, FrontendContinuesWhileArchiveWriterIsBusy) {
  const auto gate = std::make_shared<Gate>();
  ReleaseOnExit release{*gate};
  const auto options = loop_test::NearbyOptions();
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(*system_, [gate, options](const auto& task) {
    gate->Enter(task);
    return LoopClosure(options).Run(task);
  });
  const auto owner = std::this_thread::get_id();
  system_->SetOnlineSubmapDeltaCallback([this, owner](const auto& update) {
    EXPECT_EQ(std::this_thread::get_id(), owner);
    EXPECT_EQ(system_->GetKeyframeReadView().frame_count(),
              update.frontier.frame_count);
    EXPECT_EQ(system_->GetMapCorrection().pose_version,
              update.frontier.version);
  });
  Append(0, 4);
  ASSERT_TRUE(gate->Wait());
  const auto before = system_->GetKeyframeReadView();
  int estimates = 0;
  const auto collect = [&](const auto&, const auto&, double) { ++estimates; };
  for (int i = 0; i < 4; ++i) {
    ASSERT_TRUE(system_->AddLidar(test::Scan(100 + .25 * i)));
    while (system_->Update(collect) != SyncStatus::kWaiting) {
    }
  }
  EXPECT_GT(estimates, 0);
  EXPECT_EQ(system_->GetPoseFrontier().frame_count, 4u);
  EXPECT_FALSE(fs::exists(Dataset() / "frames/4"));

  gate->Release();
  system_->Finish();
  EXPECT_GT(system_->GetKeyframeReadView().frame_count(), 4u);
  EXPECT_THROW(before.ReadTimestamp(4), std::out_of_range);
}

TEST_F(PoseGraphIntegrationTest, BackgroundPoolWritesWhileLoopQueryIsBlocked) {
  for (const int threads : {4, 6}) {
    SCOPED_TRACE(threads);
    auto config = options_;
    config.exporter.directory /= "threads-" + std::to_string(threads);
    config.num_background_threads = threads;
    const auto gate = std::make_shared<Gate>();
    const auto loop = loop_test::NearbyOptions();
    config.loop_closure = loop;
    LivoSystem system(config);
    ReleaseOnExit release{*gate};
    PoseGraphTestPeer::SetLoopRunner(
        system, [gate, loop](const LoopTask& task) {
          EXPECT_TRUE(gate->Enter(task))
              << "Archive work did not progress while the loop was blocked";
          return LoopClosure(loop).Run(task);
        });
    for (std::uint64_t id = 0; id < 4; ++id)
      PoseGraphTestPeer::Enqueue(system, loop_test::DenseFrame(id, cloud_));
    PoseGraphTestPeer::FlushKeyframes(system);
    ASSERT_TRUE(gate->Wait());
    ASSERT_EQ(gate->frontier(), 4u);

    // The loop task holds one pool worker. The serial writer uses another.
    PoseGraphTestPeer::Append(system, loop_test::DenseFrame(4, cloud_));
    EXPECT_EQ(system.GetKeyframeReadView().frame_count(), 5u);
    EXPECT_NO_THROW(system.SealInput());
    gate->Release();
    system.Finish();
    EXPECT_TRUE(system.IsFinished());
    const auto report =
        InspectLoopDataset(config.exporter.directory / "keyframes");
    EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent);
  }
}

TEST(PoseGraphOptionsTest, RejectsInvalidThreadCountsBeforeIo) {
  EXPECT_EQ(SystemOptions{}.num_background_threads, 4);
  for (const int threads : {0, -1}) {
    auto options = loop_test::OnlineOptions();
    options.num_background_threads = threads;
    EXPECT_THROW(LivoSystem{options}, std::invalid_argument);
    EXPECT_FALSE(fs::exists(options.exporter.directory));
  }
}

TEST_F(PoseGraphIntegrationTest,
       DetectionOnlyFinishesWithoutPublishingAPoseUpdate) {
  auto options = loop_test::NearbyOptions();
  options.pose_graph_enabled = false;
  Start(options);
  Append(0, 4);
  system_->Finish();

  const auto stats = *system_->GetLoopStats();
  EXPECT_GT(stats.detected, 0u);
  EXPECT_EQ(stats.accepted, 0u);
  EXPECT_EQ(stats.completed, stats.detected + stats.rejected);
  EXPECT_EQ(system_->GetPoseSnapshot()->version, 0u);
  EXPECT_TRUE(fs::is_empty(Dataset() / "loop_closure" / "prepared"));
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}

TEST_F(PoseGraphIntegrationTest, CrossedBudgetDoesNotCommit) {
  const auto gate = std::make_shared<Gate>();
  auto options = loop_test::NearbyOptions();
  options.max_keyframes = 4;
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(*system_, [gate, options](const auto& task) {
    gate->Enter(task);
    return LoopClosure(options).Run(task);
  });
  ReleaseOnExit release{*gate};
  Append(0, 4);
  ASSERT_TRUE(gate->Wait());
  Enqueue(4, 6);
  gate->Release();
  system_->Finish();
  EXPECT_EQ(system_->GetPoseSnapshot()->version, 0u);
  EXPECT_EQ(system_->GetLoopStats()->submitted, 1u);
  EXPECT_GE(system_->GetLoopStats()->resource_limited, 2u);
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}

TEST_F(PoseGraphIntegrationTest, FinishDeliversEachCommittedPoseOnce) {
  Start();
  int notifications = 0;
  system_->SetOnlineSubmapDeltaCallback([&](const auto& update) {
    if (!update.pose_changes.empty()) {
      ++notifications;
      EXPECT_TRUE(fs::is_regular_file(
          Dataset() / "loop_closure/prepared" /
          (std::to_string(update.frontier.version) + ".yml")));
    }
  });
  Append(0, 4);
  system_->Finish();
  system_->Finish();
  EXPECT_GE(system_->GetLoopStats()->accepted, 1u);
  EXPECT_EQ(notifications, system_->GetLoopStats()->accepted);
  EXPECT_EQ(system_->GetPoseSnapshot()->version,
            system_->GetLoopStats()->accepted);
  EXPECT_THROW(system_->Update({}), std::logic_error);
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}

TEST_F(PoseGraphIntegrationTest, SystemCommitsAfterObserverUnsubscribes) {
  auto options = options_;
  options.exporter.directory /= "managed";
  options.loop_closure = loop_test::NearbyOptions();
  LivoSystem system(options);
  ASSERT_TRUE(system.GetLoopStats());
  EXPECT_THROW(system.ApplyPoseUpdate({}), std::logic_error);
  int keyframes = 0;
  system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
    if (update.keyframe) ++keyframes;
  });
  for (std::uint64_t id = 0; id < 4; ++id) {
    PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
  }
  EXPECT_EQ(keyframes, 4);
  EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
  system.SetOnlineSubmapDeltaCallback({});
  system.Finish();
  system.Finish();
  EXPECT_TRUE(system.IsFinished());
  const auto stats = system.GetLoopStats();
  EXPECT_GT(stats->submitted, 0u);
  EXPECT_GE(stats->accepted, 1u);
  EXPECT_EQ(system.GetPoseSnapshot()->version, stats->accepted);
  const auto report = InspectLoopDataset(options.exporter.directory / "keyframes");
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}

TEST_F(PoseGraphIntegrationTest, LateBackendFailureInvalidatesCompletion) {
  Start();
  system_->Finish();
  ASSERT_TRUE(system_->IsFinished());
  PoseGraphTestPeer::FailCompletedSystem(*system_);
  EXPECT_FALSE(system_->IsFinished());
  EXPECT_THROW(system_->Finish(), std::runtime_error);
}

TEST_F(PoseGraphIntegrationTest, PostPublicationFailureIsCommittedAndTerminal) {
  for (int variant = 0; variant < 2; ++variant) {
    auto local_options = options_;
    local_options.exporter.directory /= std::to_string(variant);
    local_options.loop_closure = loop_test::NearbyOptions();
    LivoSystem system(local_options);
    const auto dataset = local_options.exporter.directory / "keyframes";
    std::uint64_t completed_at_publication = 0;
    system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
      if (!update.pose_changes.empty()) {
        if (variant == 0)
          throw std::runtime_error("notification after publication");
        completed_at_publication = system.GetLoopStats()->completed;
        PoseGraphTestPeer::BlockPendingQueryWrite(system);
      }
    });
    for (std::uint64_t id = 0; id < 4; ++id)
      PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
    std::string error;
    try {
      system.Finish();
    } catch (const std::exception& e) {
      error = e.what();
    }
    ASSERT_FALSE(error.empty());
    EXPECT_EQ(system.GetPoseSnapshot()->version, 1u);
    if (variant == 1) {
      EXPECT_EQ(system.GetLoopStats()->accepted, 1u);
      EXPECT_GT(completed_at_publication, 0u);
      EXPECT_EQ(system.GetLoopStats()->completed, completed_at_publication);
    }
    const auto report = InspectLoopDataset(dataset);
    EXPECT_EQ(report.status, LoopRecoveryStatus::kIncomplete)
        << testing::PrintToString(report.issues);
    EXPECT_EQ(report.committed_version, 1u);
    for (int retry = 0; retry < 3; ++retry) {
      try {
        if (retry == 0) system.Finish();
        if (retry == 1) system.Update({});
        if (retry == 2) system.SealInput();
        FAIL() << "Failed session continued";
      } catch (const std::exception& e) {
        EXPECT_EQ(e.what(), error);
      }
    }
  }
}

TEST_F(PoseGraphIntegrationTest, InputOverflowStopsThePoseGraph) {
  Start();
  for (int scan = 0; scan < 64; ++scan) {
    ASSERT_TRUE(system_->AddLidar(test::Scan(100)));
  }
  ASSERT_THROW(system_->AddLidar(test::Scan(100)), std::overflow_error);
  EXPECT_THROW(system_->Update({}), std::overflow_error);
  EXPECT_THROW(system_->Finish(), std::overflow_error);
  EXPECT_FALSE(system_->IsFinished());
  EXPECT_TRUE(fs::exists(Dataset() / "loop_closure/failure.yml"));
}

TEST_F(PoseGraphIntegrationTest, UnknownWorkerExceptionIsPreserved) {
  Start();
  PoseGraphTestPeer::SetLoopRunner(
      *system_, [](const auto&) -> LoopAdmissionResult { throw 29; });
  try {
    Append(0, 4);
    system_->Finish();
    FAIL();
  } catch (int value) {
    EXPECT_EQ(value, 29);
  }
  EXPECT_THROW(system_->Finish(), int);
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kIncomplete);
  EXPECT_EQ(report.committed_version, 0u);
}

TEST_F(PoseGraphIntegrationTest, RejectsMalformedRunnerNoiseBeforePreparing) {
  const auto options = loop_test::NearbyOptions();
  Start(options);
  PoseGraphTestPeer::SetLoopRunner(
      *system_, [options](const auto& task) {
        auto result = LoopClosure(options).Run(task);
        if (result.proposal)
          result.proposal->loop.constraint.translation_sigma_m = .3;
        return result;
      });
  Append(0, 4);
  EXPECT_THROW(system_->Finish(), std::invalid_argument);
  EXPECT_EQ(system_->GetPoseSnapshot()->version, 0u);
  EXPECT_FALSE(fs::exists(Dataset() / "loop_closure/prepared/1.yml"));
}

TEST_F(PoseGraphIntegrationTest,
       PreparationAndPoseWriteFailuresLeaveNoFalseCommit) {
  for (int variant = 0; variant < 2; ++variant) {
    auto local = options_;
    local.exporter.directory /= "before-pose-" + std::to_string(variant);
    local.loop_closure = loop_test::NearbyOptions();
    LivoSystem system(local);
    const auto dataset = local.exporter.directory / "keyframes";
    const auto folder = variant == 0 ? dataset / "loop_closure/prepared"
                                     : dataset / "online_submaps/poses";
    fs::create_directory(folder / ".pending-1.yml");
    for (std::uint64_t id = 0; id < 4; ++id)
      PoseGraphTestPeer::Append(system, loop_test::DenseFrame(id, cloud_));
    EXPECT_THROW(system.Finish(), std::exception);
    EXPECT_EQ(system.GetPoseSnapshot()->version, 0u);
    const auto report = InspectLoopDataset(dataset);
    EXPECT_EQ(report.status, LoopRecoveryStatus::kIncomplete)
        << testing::PrintToString(report.issues);
    EXPECT_EQ(report.committed_version, 0u);
    EXPECT_EQ(report.uncommitted_prepared.size(),
              static_cast<std::size_t>(variant));
  }
}

TEST_F(PoseGraphIntegrationTest,
       AcceptedLoopBudgetStopsDispatchWithoutStoppingInput) {
  auto options = loop_test::NearbyOptions();
  options.max_loops = 1;
  auto wake = std::make_shared<BackendWake>();
  Start(options, [wake] { wake->Notify(); });
  EXPECT_EQ(system_->GetSlamStatus().loop_state, LoopState::kOptimizing);
  Enqueue(0, 4);
  for (int event = 1; system_->GetPoseFrontier().version == 0; ++event) {
    ASSERT_TRUE(wake->WaitFor(event));
    system_->Update({});
  }
  Append(4, 7);
  EXPECT_EQ(system_->GetSlamStatus().loop_state, LoopState::kBudgetReached);
  system_->Finish();
  EXPECT_EQ(system_->GetLoopStats()->accepted, 1u);
  EXPECT_EQ(system_->GetLoopStats()->submitted, 1u);
  EXPECT_EQ(system_->GetLoopStats()->frame_count, 7u);
  const auto report = InspectLoopDataset(Dataset());
  EXPECT_EQ(report.status, LoopRecoveryStatus::kConsistent)
      << testing::PrintToString(report.issues);
}
}  // namespace
}  // namespace livo_atlas
