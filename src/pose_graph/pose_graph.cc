#include "pose_graph/pose_graph.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "common/thread_pool.h"
#include "common/timing.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/core/system_options.h"
#include "loop_closure/loop_query.h"
#include "pose_graph/loop_commit.h"
#include "pose_graph/online_submap_archive.h"

namespace livo_atlas::pose_graph {
namespace {

constexpr int kMaxWorkItemsPerDrain = 16;

void Require(bool condition, const char* message) {
  if (!condition) throw std::invalid_argument(message);
}

}  // namespace

PoseGraph::PoseGraph(const SystemOptions& options,
                     std::function<void()> on_ready)
    : keyframes_(options.exporter.directory / "keyframes",
                 options.frontend.calibration),
      keyframe_group_builder_(options.submaps.max_keyframes),
      on_ready_(std::move(on_ready)),
      stage_timing_(options.stage_timing),
      num_background_threads_(options.num_background_threads),
      thread_pool_(
          std::make_unique<ThreadPool>(options.num_background_threads)) {
  LOG(INFO) << "pose_graph.num_background_threads="
            << options.num_background_threads;
  if (options.max_pending_keyframes)
    options_.max_pending_keyframes = *options.max_pending_keyframes;
  if (!options.submaps.enabled) return;
  const auto directory = options.exporter.directory / "keyframes";
  if (options.submap_mode == SubmapMode::kOnline) {
    online_submap_archive_ = std::make_unique<OnlineSubmapArchive>(
        directory / "online_submaps", keyframes_,
        options.submaps.max_keyframes, options.online_submaps);
  } else {
    keyframe_group_store_ = std::make_unique<SubmapStore>(
        directory / "submaps", keyframes_,
        options.submaps.max_keyframes);
  }
}

PoseGraph::~PoseGraph() { Stop(); }

KeyframeReadView PoseGraph::InitialReadView() const {
  return keyframes_.CaptureReadView();
}

void PoseGraph::EnableLoops(LoopAdmissionOptions options, LoopTaskRunner runner,
                            bool standalone) {
  // Registration precedes the first queued archive operation.
  journal_ = std::make_unique<LoopClosureStore>(InitialReadView(), options);
  options_ = std::move(options);
  runner_ = std::move(runner);
  standalone_ = standalone;
}

void PoseGraph::Enqueue(WorkItem item, bool keyframe) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
  if (stopping_) throw std::logic_error("Pose graph has stopped");
  if (keyframe && queued_keyframes_ >= options_.max_pending_keyframes)
    throw std::overflow_error("pose_graph.max_pending_keyframes exceeded");
  queue_.push_back(std::move(item));
  if (keyframe) {
    ++queued_keyframes_;
    peak_queued_keyframes_ =
        std::max(peak_queued_keyframes_, queued_keyframes_);
  }
  idle_ = false;
  ScheduleDrainLocked();
}

void PoseGraph::AddKeyframe(std::shared_ptr<const Keyframe> keyframe) {
  Enqueue({StartTiming(stage_timing_),
           [this, keyframe = std::move(keyframe)]() mutable {
             AppendKeyframe(std::move(keyframe));
             return WorkItem::Result::kDoNotRunOptimization;
           }},
          /*keyframe=*/true);
}

std::shared_ptr<const ControlReceipt> PoseGraph::EnqueueControl(
    std::function<std::exception_ptr()> task) {
  auto receipt = std::make_shared<ControlReceipt>();
  Enqueue({{}, [this, task = std::move(task), receipt] {
             auto rejection = task();
             {
               std::lock_guard<std::mutex> lock(mutex_);
               receipt->rejection_ = std::move(rejection);
               receipt->done_ = true;
             }
             condition_.notify_all();
             return WorkItem::Result::kDoNotRunOptimization;
           }},
          /*keyframe=*/false);
  return receipt;
}

std::shared_ptr<const ControlReceipt> PoseGraph::SealInput() {
  return EnqueueControl([this]() -> std::exception_ptr {
    if (online_submap_archive_) {
      auto view = keyframes_.CaptureReadView();
      if (auto update = online_submap_archive_->SealInput()) {
        RecordMembership(update->revisions);
        PublishCommit({std::move(view), std::move(update),
                       online_submap_archive_->correction()});
      }
    } else if (keyframe_group_store_) {
      if (const auto tail = keyframe_group_builder_.Finish()) {
        keyframe_group_store_->Append(*tail);
      }
    }
    return {};
  });
}

std::shared_ptr<const ControlReceipt> PoseGraph::ApplyPoseUpdate(
    PoseUpdate update) {
  return EnqueueControl(
      [this, update = std::move(update)]() -> std::exception_ptr {
        const auto start = StartTiming(stage_timing_);
        std::shared_ptr<const PoseSnapshot> candidate;
        try {
          candidate = std::make_shared<const PoseSnapshot>(
              online_submap_archive_->PreparePoseUpdate(update));
        } catch (const std::invalid_argument&) {
          // A stale or malformed external proposal leaves the writer open.
          return std::current_exception();
        } catch (const std::overflow_error&) {
          return std::current_exception();
        }
        auto view = keyframes_.CaptureReadView();
        auto delta = online_submap_archive_->WritePoses(std::move(candidate));
        PublishCommit({std::move(view), std::move(delta),
                       online_submap_archive_->correction()});
        LogStageTiming("pose_commit", start);
        return {};
      });
}

std::shared_ptr<const ControlReceipt> PoseGraph::FinishArchive() {
  return EnqueueControl([this]() -> std::exception_ptr {
    if (journal_ && !standalone_abandoned_) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.peak_queued_keyframes = peak_queued_keyframes_;
      }
      journal_->Finish(stats_);
    }
    return {};
  });
}

void PoseGraph::ScheduleDrainLocked() {
  if (drain_scheduled_ || awaiting_delivery_ || stopping_ || failure_) return;
  auto task = std::make_unique<Task>();
  task->SetWorkItem([this] { DrainWorkQueue(); });
  thread_pool_->Schedule(std::move(task));
  drain_scheduled_ = true;
  idle_ = false;
}

void PoseGraph::DrainWorkQueue() noexcept {
  try {
    for (int count = 0; count < kMaxWorkItemsPerDrain; ++count) {
      WorkItem item;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (standalone_abandoned_) {
          pending_query_id_.reset();
          active_query_id_.reset();
        }
        if (awaiting_delivery_ || stopping_ || failure_) break;
        if (!query_report_) {
          if (queue_.empty()) break;
          item = std::move(queue_.front());
          queue_.pop_front();
        }
      }
      if (item.task) {
        LogStageTiming("pose_graph_queue_wait", item.time);
        item.task();
      } else {
        WriteQueryReport();
      }
      WriteLoopEvents();
    }
    DispatchLoopQuery();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      published_stats_ = stats_;
      drain_scheduled_ = false;
      if (standalone_abandoned_) {
        pending_query_id_.reset();
        active_query_id_.reset();
      }
      // A delivery acknowledgement or first standalone poll can arrive
      // after DispatchLoopQuery checks its conditions and before this drain
      // exits.
      if (!queue_.empty() || query_report_ || CanDispatchLoopQueryLocked())
        ScheduleDrainLocked();
      idle_ = !drain_scheduled_ && !awaiting_delivery_ && !active_query_id_ &&
              !pending_query_id_;
    }
    condition_.notify_all();
  } catch (...) {
    Cancel(std::current_exception());
  }
}

void PoseGraph::PublishCommit(ArchiveCommit commit, bool appended_keyframe,
                        SteadyClock::time_point loop_dispatch_time) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (appended_keyframe) --queued_keyframes_;
    publication_.emplace(std::move(commit));
    awaiting_delivery_ = true;
    publication_time_ = StartTiming(stage_timing_);
    published_loop_dispatch_time_ = loop_dispatch_time;
    published_stats_ = stats_;
  }
  condition_.notify_all();
  if (on_ready_) on_ready_();
}

ArchiveProgress PoseGraph::TakeProgress() {
  std::lock_guard<std::mutex> lock(mutex_);
  return {std::exchange(publication_, std::nullopt), failure_};
}

void PoseGraph::AcknowledgeCommit() {
  SteadyClock::time_point published, loop_dispatch, acknowledged;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    published = publication_time_;
    publication_time_ = {};
    loop_dispatch = std::exchange(published_loop_dispatch_time_, {});
    // The owner has applied this commit and completed its callbacks. Capture
    // the endpoint before another queued query can change dispatch_time_.
    acknowledged = StartTiming(loop_dispatch != SteadyClock::time_point{});
    awaiting_delivery_ = false;
    ScheduleDrainLocked();
  }
  LogStageTiming("archive_publication_wait", published);
  if (loop_dispatch != SteadyClock::time_point{}) {
    LogStageTiming("loop_pose_delivery_latency", acknowledged - loop_dispatch);
    LogStageTiming("loop_pose_publication_wait", acknowledged - published);
  }
}

std::optional<std::exception_ptr> PoseGraph::CheckControl(
    const ControlReceipt& receipt) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!receipt.done_) return std::nullopt;
  return receipt.rejection_;
}

LoopSessionStats PoseGraph::GetStats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto stats = published_stats_;
  stats.peak_queued_keyframes = peak_queued_keyframes_;
  return stats;
}

bool PoseGraph::Drained() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return idle_ && !failure_;
}

void PoseGraph::Wait(const ControlReceipt* receipt, bool poll_standalone) {
  std::unique_lock<std::mutex> lock(mutex_);
  condition_.wait(lock, [this, receipt, poll_standalone] {
    return idle_ || stopping_ || failure_ || publication_ ||
           (receipt && receipt->done_) ||
           (poll_standalone && standalone_result_);
  });
}

void PoseGraph::RethrowFailure() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
}

std::exception_ptr PoseGraph::Cancel(std::exception_ptr error) noexcept {
  bool first_failure = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!failure_ && error) {
      failure_ = std::move(error);
      first_failure = true;
    }
    error = failure_;
  }
  condition_.notify_all();
  if (first_failure && on_ready_) on_ready_();
  return error;
}

void PoseGraph::Stop() {
  std::unique_ptr<ThreadPool> pool;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    pool = std::move(thread_pool_);
  }
  condition_.notify_all();
  pool.reset();
  // Finish can still take a durable publication after a terminal error.
  queue_.clear();
  standalone_result_.reset();
  query_report_.reset();
  if (journal_ && failure_ && !failure_written_) {
    journal_->WriteFailure(failure_);
    failure_written_ = true;
  }
}

void PoseGraph::AppendKeyframe(std::shared_ptr<const Keyframe> keyframe) {
  if (journal_) {
    Require(!stats_.frame_count || keyframe->timestamp >= last_keyframe_time_,
            "Observed raw keyframes are not ordered");
    last_keyframe_time_ = keyframe->timestamp;
    if (!budget_stopped_) timestamps_.push_back(keyframe->timestamp);
  }
  const auto write_start = StartTiming(stage_timing_);
  keyframes_.Append(*keyframe);
  auto view = keyframes_.CaptureReadView();
  LogStageTiming("keyframe_write", write_start);
  std::optional<OnlineSubmapDelta> update;
  if (online_submap_archive_) {
    update = online_submap_archive_->Append(std::move(keyframe));
  } else if (keyframe_group_store_) {
    if (const auto group = keyframe_group_builder_.AddKeyframe(keyframe->id))
      keyframe_group_store_->Append(*group);
  }
  stats_.frame_count = view.frame_count();
  const auto correction = online_submap_archive_
                              ? online_submap_archive_->correction()
                              : std::nullopt;
  if (update) {
    // These bounded revisions also update the loop candidate index.
    RecordMembership(update->revisions);
  }
  PublishCommit({std::move(view), std::move(update), correction},
                /*appended_keyframe=*/true);
}

void PoseGraph::RecordMembership(const std::vector<OnlineSubmap>& revisions) {
  if (!journal_) return;
  for (const auto& group : revisions) {
    if (group.state == OnlineSubmapState::kSealed)
      latest_sealed_submap_id_ = group.primary.id;
  }
  if (stats_.frame_count > options_.max_keyframes) StopDispatch();
  if (budget_stopped_) return;
  for (const auto& group : revisions) {
    const auto id = group.primary.id;
    if (id == submaps_.size()) {
      submaps_.push_back(group);
    } else {
      submaps_.back() = group;
    }
    if (group.state == OnlineSubmapState::kSealed) QueueQuery(id);
  }
}

void PoseGraph::QueueQuery(std::uint64_t query_id) {
  if (budget_stopped_) return;
  if (pending_query_id_ && *pending_query_id_ != query_id) {
    if (!coalesced_) {
      coalesced_ = CoalescedQueries{*pending_query_id_, *pending_query_id_, 0};
    }
    coalesced_->first = std::min(coalesced_->first, *pending_query_id_);
    coalesced_->last = std::max(coalesced_->last, *pending_query_id_);
    ++coalesced_->count;
    ++stats_.skipped;
  }
  pending_query_id_ = query_id;
  stats_.peak_pending = 1;
}

void PoseGraph::StopDispatch() {
  if (budget_stopped_) return;
  budget_stopped_ = true;
  pending_query_id_.reset();
  ++stats_.resource_limited;
  resource_limit_query_ = latest_sealed_submap_id_;
}

void PoseGraph::WriteLoopEvents() {
  if (coalesced_) {
    journal_->WriteCoalesced(coalesced_->first, coalesced_->last,
                             coalesced_->count);
    coalesced_.reset();
  }
  if (resource_limit_query_) {
    journal_->WriteResourceLimit(*resource_limit_query_, stats_.frame_count);
    resource_limit_query_.reset();
  }
}

LoopAdmissionInput PoseGraph::CurrentInput(std::uint64_t query_id) const {
  LoopAdmissionInput input;
  input.query_id = query_id;
  input.poses = online_submap_archive_->MaterializePoses();
  input.raw_poses = online_submap_archive_->raw_poses();
  input.accepted_loops = accepted_loops_;
  for (const auto& group : submaps_) {
    if (group.state != OnlineSubmapState::kSealed) break;
    input.submaps.push_back(
        {group, timestamps_.at(group.primary.keyframe_ids.front()),
         timestamps_.at(group.primary.keyframe_ids.back()),
         input.poses.poses.at(group.primary.anchor_keyframe_id)
             .parent_from_body(),
         input.poses.version, input.poses.frame_count,
         input.poses.optimized_frame_count});
  }
  Require(query_id < input.submaps.size(), "Unknown pending loop query");
  return input;
}

bool PoseGraph::CanDispatchLoopQueryLocked() const {
  return pending_query_id_ && !active_query_id_ && !query_report_ &&
         !stopping_ && !failure_ && !awaiting_delivery_ && queue_.empty() &&
         !standalone_abandoned_ && (!standalone_ || standalone_polling_);
}

void PoseGraph::DispatchLoopQuery() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!CanDispatchLoopQueryLocked()) return;
  }
  LoopTask query{stats_.submitted + 1, CurrentInput(*pending_query_id_),
                 timestamps_, keyframes_.CaptureReadView()};
  auto payload = std::make_shared<LoopTaskResult>(
      LoopTaskResult{std::move(query), {}, {}});
  auto task = std::make_unique<Task>();
  task->SetWorkItem([this, payload] { RunQuery(payload); });
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!CanDispatchLoopQueryLocked()) return;
    // Include submission and any work that starts before Schedule returns.
    dispatch_time_ = StartTiming(stage_timing_);
    thread_pool_->Schedule(std::move(task));
  }
  active_query_id_ = *pending_query_id_;
  pending_query_id_.reset();
  ++stats_.submitted;
  stats_.peak_work_payloads = 1;
}

void PoseGraph::RunQuery(std::shared_ptr<LoopTaskResult> payload) noexcept {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_ || failure_ || standalone_abandoned_) return;
  }
  try {
    if (!runner_) {
      const auto prepare_start = StartTiming(stage_timing_);
      auto prepared = PrepareLoopTask(payload->task, options_);
      LogStageTiming("loop_query_prepare", prepare_start);
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_ || failure_ || standalone_abandoned_) return;
      // Register the full DAG before Stop can begin destroying the pool.
      // Geometry preparation and verification execute outside this lock.
      ScheduleLoopQuery(payload, options_, std::move(prepared), *thread_pool_,
                        num_background_threads_, [this](auto result) {
                          DeliverQuery(std::move(result));
                        }, stage_timing_);
      return;
    }
    payload->admission = runner_(payload->task);
  } catch (...) {
    payload->error = std::current_exception();
  }
  DeliverQuery(std::move(payload));
}

void PoseGraph::DeliverQuery(std::shared_ptr<LoopTaskResult> payload) noexcept {
  try {
    const auto ready = StartTiming(stage_timing_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_ || failure_ || standalone_abandoned_) return;
      if (standalone_) {
        standalone_ready_ = ready;
        standalone_result_ = std::move(payload);
      } else {
        // The completion follows earlier frames even on a full input queue.
        queue_.push_back(MakeLoopCompletionWork(std::move(payload), ready));
        ScheduleDrainLocked();
      }
    }
    condition_.notify_all();
  } catch (...) {
    Cancel(std::current_exception());
  }
}

WorkItem PoseGraph::MakeLoopCompletionWork(
    std::shared_ptr<const LoopTaskResult> result,
    SteadyClock::time_point ready) {
  return {{}, [this, result = std::move(result), ready]() mutable {
            LogStageTiming("loop_result_queue_wait", ready);
            const auto start = StartTiming(stage_timing_);
            CompleteLoopQuery(std::move(result));
            LogStageTiming("loop_result_acceptance", start);
            return WorkItem::Result::kDoNotRunOptimization;
          }};
}

void PoseGraph::PollStandalone() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
  if (standalone_result_) {
    queue_.push_back(MakeLoopCompletionWork(std::move(standalone_result_),
                                           standalone_ready_));
    ScheduleDrainLocked();
  } else if (!standalone_polling_) {
    standalone_polling_ = true;
    ScheduleDrainLocked();
  }
}

void PoseGraph::AbandonStandalone() noexcept {
  try {
    std::lock_guard<std::mutex> lock(mutex_);
    standalone_abandoned_ = true;
    standalone_result_.reset();
    ScheduleDrainLocked();
  } catch (...) {
    Cancel(std::current_exception());
  }
}

void PoseGraph::CompleteLoopQuery(
    std::shared_ptr<const LoopTaskResult> result) {
  if (!active_query_id_) return;
  const auto disposition = ClassifyLoopResult(*result);
  if (disposition == LoopDisposition::kFailed) {
    try {
      journal_->WriteQuery(*result, disposition, stats_.pose_version,
                           stats_.frame_count);
    } catch (...) {
      // The original worker exception owns terminal failure.
    }
    std::rethrow_exception(result->error);
  }
  if (disposition == LoopDisposition::kAccepted) {
    const auto start = StartTiming(stage_timing_);
    auto view = keyframes_.CaptureReadView();
    auto candidate = std::make_shared<const PoseSnapshot>(
        online_submap_archive_->PreparePoseUpdate(
            result->admission->proposal->update));
    journal_->WritePrepared(*result, *candidate);
    auto delta = online_submap_archive_->WritePoses(std::move(candidate));
    stats_.pose_version = delta.frontier.version;
    RecordDisposition(disposition);
    // Keep the accepted version available if delivery or reporting fails.
    query_report_ = QueryReport{std::move(result), disposition};
    PublishCommit({std::move(view), std::move(delta),
                   online_submap_archive_->correction()},
                  /*appended_keyframe=*/false, dispatch_time_);
    LogStageTiming("pose_commit", start);
  } else {
    journal_->WriteQuery(*result, disposition, stats_.pose_version,
                         stats_.frame_count);
    RecordDisposition(disposition);
  }
}

LoopDisposition PoseGraph::ClassifyLoopResult(const LoopTaskResult& result) {
  LogStageTiming(
      options_.pose_graph_enabled ? "loop_optimization_result_latency"
                                  : "loop_detection_result_latency",
      dispatch_time_);
  if (result.error) return LoopDisposition::kFailed;
  Require(result.admission.has_value(),
          "Worker returned no admission or exception");
  if (stage_timing_) {
    for (const auto& candidate : result.admission->candidates)
      LogStageSeconds("loop_registration",
                      candidate.verification.elapsed_seconds);
    if (result.admission->trial) {
      LogStageSeconds("loop_graph_build",
                      result.admission->trial->graph_build_seconds);
      LogStageSeconds("loop_solve", result.admission->trial->solve_seconds);
    }
  }
  if (budget_stopped_ ||
      result.admission->status == LoopAdmissionStatus::kResourceLimit)
    return LoopDisposition::kResourceLimit;
  if (result.admission->status == LoopAdmissionStatus::kDetected) {
    Require(!options_.pose_graph_enabled &&
                result.admission->detected_target_id &&
                !result.admission->proposal,
            "Invalid detection-only result");
    return LoopDisposition::kDetected;
  }
  if (!result.admission->proposal) {
    Require(result.admission->status != LoopAdmissionStatus::kProposed,
            "Proposed status has no proposal");
    return LoopDisposition::kRejected;
  }
  Require(options_.pose_graph_enabled,
          "Pose graph is disabled for this loop session");
  const auto& proposal = *result.admission->proposal;
  Require(proposal.loop.constraint.rotation_sigma_rad ==
                  options_.loop_rotation_sigma_rad &&
              proposal.loop.constraint.translation_sigma_m ==
                  options_.loop_translation_sigma_m,
          "Loop runner changed the fixed constraint noise");
  const auto current = CurrentInput(result.task.input.query_id);
  if (ValidateLoopCommit(result.task, *result.admission, current,
                         timestamps_) == LoopCommitStatus::kStale)
    return LoopDisposition::kStale;
  candidate_loops_ = accepted_loops_;
  candidate_loops_.push_back(proposal.loop);
  return LoopDisposition::kAccepted;
}

void PoseGraph::RecordDisposition(LoopDisposition disposition) {
  switch (disposition) {
    case LoopDisposition::kAccepted:
      accepted_loops_.swap(candidate_loops_);
      ++stats_.accepted;
      break;
    case LoopDisposition::kStale:
      ++stats_.stale;
      if (!pending_query_id_) QueueQuery(*active_query_id_);
      break;
    case LoopDisposition::kResourceLimit:
      ++stats_.resource_limited;
      break;
    case LoopDisposition::kRejected:
      ++stats_.rejected;
      break;
    case LoopDisposition::kDetected:
      ++stats_.detected;
      break;
    case LoopDisposition::kFailed:
      throw std::logic_error("Cannot record a failed loop task");
  }
  candidate_loops_.clear();
  ++stats_.completed;
  active_query_id_.reset();
}

void PoseGraph::WriteQueryReport() {
  journal_->WriteQuery(*query_report_->result, query_report_->disposition,
                       stats_.pose_version, stats_.frame_count);
  query_report_.reset();
  if (stats_.accepted >= options_.max_loops) StopDispatch();
}

}  // namespace livo_atlas::pose_graph
