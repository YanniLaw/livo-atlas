#ifndef LIVO_ATLAS_CORE_KEYFRAME_TRAJECTORY_WORKER_H_
#define LIVO_ATLAS_CORE_KEYFRAME_TRAJECTORY_WORKER_H_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "livo_atlas/core/keyframe_trajectory_worker_options.h"
#include "livo_atlas/core/online_submap_update.h"
#include "livo_atlas/io/keyframe_read_view.h"
#include "livo_atlas/mapping/trajectory_snapshot.h"

namespace livo_atlas {
class LivoSystem;

struct KeyframeTrajectoryWorkerStats {
  std::uint64_t observed = 0, submitted = 0, coalesced = 0, delivered = 0;
  std::uint64_t resource_limited = 0, failed = 0, timestamp_reads = 0;
  std::uint64_t peak_work_payloads = 0, peak_pending = 0;
  std::uint64_t last_revision = 0, last_pose_version = 0, last_frame_count = 0;
  double max_observe_seconds = 0, max_poll_seconds = 0;
  double max_worker_seconds = 0, last_latency_seconds = 0;
  bool finished = false;
  std::string error;
};

// The system owner observes updates, schedules builds, and finishes the worker.
// The worker reads a pose snapshot and a fixed keyframe read view. The callback
// borrows the result on the worker thread. Captured assets must outlive the
// join.
class KeyframeTrajectoryWorker {
 public:
  using SnapshotCallback = std::function<void(const TrajectorySnapshot&)>;

  KeyframeTrajectoryWorker(LivoSystem& system,
                           KeyframeTrajectoryWorkerOptions options,
                           SnapshotCallback on_snapshot);
  ~KeyframeTrajectoryWorker();
  KeyframeTrajectoryWorker(const KeyframeTrajectoryWorker&) = delete;
  KeyframeTrajectoryWorker& operator=(const KeyframeTrajectoryWorker&) = delete;

  void Observe(const OnlineSubmapUpdate& update) noexcept;
  void ObserveDelta(const OnlineSubmapDelta& update) noexcept;
  void SchedulePendingBuild();
  void Finish();
  KeyframeTrajectoryWorkerStats GetStats() const;

 private:
  using Clock = std::chrono::steady_clock;

  struct PendingUpdate {
    TrajectorySnapshot header;
    std::shared_ptr<const PoseSnapshot> poses;
    Clock::time_point observed_at;
  };

  struct BuildJob {
    PendingUpdate update;
    std::optional<KeyframeReadView> keyframe_view;
  };

  void SchedulePendingBuild(bool force);
  void ObserveFrontier(
      std::optional<PoseFrontier> frontier,
      const std::shared_ptr<const PoseSnapshot>& poses) noexcept;
  void Run();
  void Stop();
  void RecordFailure(const std::string& error);

  LivoSystem& system_;
  const KeyframeTrajectoryWorkerOptions options_;
  const SnapshotCallback on_snapshot_;
  std::string producer_id_;
  TrajectorySnapshot latest_header_;
  std::optional<PendingUpdate> pending_update_;
  std::exception_ptr observe_error_;
  std::uint64_t revision_ = 0;
  bool have_source_ = false, terminal_pending_ = false, finished_ = false;

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::optional<BuildJob> build_job_;
  KeyframeTrajectoryWorkerStats stats_;
  Clock::time_point last_delivery_;
  bool busy_ = false, failed_ = false, have_delivery_ = false;
  std::atomic<bool> stopping_{false};
  std::thread thread_;
  // Worker-only metadata cache. It never retains clouds, images or raw poses.
  std::vector<double> timestamps_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_CORE_KEYFRAME_TRAJECTORY_WORKER_H_
