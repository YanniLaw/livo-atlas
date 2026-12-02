#ifndef LIVO_ATLAS_GAUSSIAN_ONLINE_GAUSSIAN_MAPPER_H_
#define LIVO_ATLAS_GAUSSIAN_ONLINE_GAUSSIAN_MAPPER_H_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "livo_atlas/camera/camera_config.h"
#include "livo_atlas/core/online_gaussian_options.h"
#include "livo_atlas/core/online_submap_update.h"
#include "livo_atlas/gaussian/gaussian_free_camera.h"
#include "livo_atlas/gaussian/gaussian_map_index.h"
#include "livo_atlas/gaussian/gaussian_render.h"
#include "livo_atlas/gaussian/gaussian_render_snapshot.h"
#include "livo_atlas/gaussian/holdout_split.h"
#include "livo_atlas/io/keyframe_read_view.h"

namespace livo_atlas {

class LivoSystem;

// A confirmed, owned RGB image and the exact pose frontier used to train it.
struct GaussianPreview {
  std::string session_id;
  std::uint64_t job_id = 0, submap_id = 0, pose_version = 0, generation = 0;
  std::uint64_t membership_revision = 0, frame_count = 0;
  std::uint64_t optimized_frame_count = 0;
  std::vector<std::uint64_t> frame_ids;
  RigidTransform parent_from_submap;
  double capture_time = 0, rgb_l1 = 0, depth_l1_m = 0;
  double latency_seconds = 0, worker_seconds = 0, confirmed_at_unix_seconds = 0;
  int width = 0, height = 0, steps = 0, gaussian_count = 0;
  int supervised_depth_pixels = 0;
  bool nonzero_gradient = false, parameter_updated = false;
  std::uint64_t gpu_peak_allocated_bytes = 0, gpu_peak_reserved_bytes = 0;
  std::uint64_t worker_peak_rss_bytes = 0;
  GaussianOperation operation = GaussianOperation::kView;
  std::vector<std::uint8_t> rgb;
};

struct OnlineGaussianStats {
  std::uint64_t observed = 0, submitted = 0, coalesced = 0;
  std::uint64_t skipped_no_image = 0, skipped_no_depth = 0,
                resource_limited = 0;
  std::uint64_t completed = 0, accepted = 0, stale = 0, resets = 0, failed = 0;
  std::uint64_t pending = 0, in_flight = 0, peak_pending = 0,
                peak_in_flight = 0;
  std::uint64_t pose_version = 0, generation = 0, submap_id = 0;
  std::uint64_t checkpoints = 0, loads = 0, rebinds = 0, rebuilds = 0,
                prunes = 0;
  std::uint64_t map_sequence = 0, indexed = 0, missing = 0, needs_rebuild = 0;
  std::uint64_t dirty = 0, asset_bytes = 0;
  // Confirmed training with depth supervision, gradients and parameter changes.
  std::uint64_t effective_training_jobs = 0;
  bool incomplete_shutdown = false;
  bool has_submap = false, finished = false;
  double max_observe_seconds = 0, max_poll_seconds = 0,
         last_latency_seconds = 0;
  double max_latency_seconds = 0, total_latency_seconds = 0;
  // Confirmation latency buckets: <= 0.1, 0.25, 0.5, 1, 2, 5, 10, > 10 s.
  std::array<std::uint64_t, 8> latency_buckets{};
  std::string error;
};

// Observe, Poll, Finish and queries belong to the LivoSystem owner thread.
// Socket, reconstruction and filesystem operations belong to one worker thread.
class OnlineGaussianMapper {
 public:
  OnlineGaussianMapper(LivoSystem& system, CameraConfig camera,
                       OnlineGaussianOptions options);
  ~OnlineGaussianMapper();
  OnlineGaussianMapper(const OnlineGaussianMapper&) = delete;
  OnlineGaussianMapper& operator=(const OnlineGaussianMapper&) = delete;

  void Observe(const OnlineSubmapUpdate& update) noexcept;
  void ObserveDelta(const OnlineSubmapDelta& update) noexcept;
  void Poll() noexcept;
  void Finish() noexcept;
  // Terminal owner-thread operation after the source and its backend finish.
  // The source must remain alive for this call. Ordinary Finish stays fast.
  GaussianFinalizationResult Finalize(
      std::chrono::milliseconds timeout) noexcept;
  std::shared_ptr<const GaussianPreview> GetLatestPreview() const;
  OnlineGaussianStats GetStats() const;
  std::shared_ptr<const GaussianRender> GetLatestRender() const;
  GaussianRenderStats GetRenderStats() const;
  GaussianRenderSnapshot GetRenderSnapshot() const;
  bool RequestFreeCamera(const GaussianFreeCameraRequest& camera) noexcept;
  std::shared_ptr<const GaussianFreeCameraResult> GetLatestFreeCamera() const;
  std::optional<GaussianFreeCameraExpiry> TakeFreeCameraExpiry() noexcept;
  GaussianFreeCameraStats GetFreeCameraStats() const;
  std::shared_ptr<const GaussianMapSnapshot> GetMapSnapshot() const;
  std::vector<GaussianEvaluationStatus> GetEvaluationStatus() const;

 private:
  friend class OnlineGaussianMapperTestPeer;

  using Clock = std::chrono::steady_clock;

  struct Source {
    std::shared_ptr<const Keyframe> keyframe;
    std::shared_ptr<const PoseSnapshot> poses;
    OnlineSubmap submap;
    std::uint64_t generation = 0, job_id = 0;
    Clock::time_point observed_at;
    PoseFrontier frontier;
  };

  enum class CommandKind {
    kReset,
    kView,
    kDecision,
    kSave,
    kStatus,
    kActivate,
    kCheckpoint,
    kWriteMap,
    kMapCommitted,
    kPrune,
    kRender,
    kFreeCamera,
    kSaveRender,
    kEvaluate,
    kEvaluationStatus
  };

  struct Command {
    CommandKind kind = CommandKind::kReset;
    Source source;
    std::shared_ptr<const GaussianPreview> preview;
    std::optional<std::uint64_t> submap_id;
    std::uint64_t generation = 0, pose_version = 0;
    // Prune, mapper status and evaluation status use independent revisions.
    std::uint64_t map_sequence = 0;
    std::uint64_t status_sequence = 0;
    std::uint64_t evaluation_sequence = 0;
    bool accept = false, ready = false;
    std::string preview_name;
    GaussianTarget target;
    GaussianOperation operation = GaussianOperation::kView;
    std::uint64_t job_id = 0, asset_id = 0;
    std::optional<GaussianContentId> content;
    std::optional<GaussianAssetReference> asset;
    std::shared_ptr<const GaussianMapSnapshot> map;
    std::vector<std::uint64_t> frame_ids, asset_ids;
    int gaussian_count = 0;
    std::optional<GaussianRenderRequest> render_request;
    std::optional<GaussianFreeCameraRequest> free_camera_request;
    std::vector<GaussianFreeCameraSource> free_camera_sources;
    std::uint64_t free_camera_map_sequence = 0;
    std::shared_ptr<const GaussianRender> render;
    std::optional<GaussianRenderMetadata> render_metadata;
    std::optional<GaussianEvaluationRequest> evaluation;
    std::optional<KeyframeReadView> keyframes;
    std::shared_ptr<const std::vector<GaussianEvaluationStatus>>
        evaluation_status;
  };

  enum class ReplyKind {
    kConnected,
    kReset,
    kCandidate,
    kConfirmed,
    kSkipped,
    kSaved,
    kStatus,
    kActivated,
    kCheckpoint,
    kMapWritten,
    kMapCommitted,
    kPruned,
    kRendered,
    kRenderError,
    kRenderSaved,
    kFreeCameraRendered,
    kFreeCameraError,
    kEvaluated,
    kEvaluationError,
    kEvaluationStatus,
    kError
  };

  struct Reply {
    ReplyKind kind = ReplyKind::kError;
    Command command;
    std::shared_ptr<GaussianPreview> preview;
    std::string detail;
    std::string evaluation_report_sha256;
    std::string evaluation_error_code;
    std::optional<GaussianAssetReference> asset;
    std::shared_ptr<GaussianRender> render;
    std::shared_ptr<GaussianFreeCameraResult> free_camera;
  };

  void Run() noexcept;
  void ObserveUpdate(const OnlineSubmapUpdate* full,
                     const OnlineSubmapDelta* delta) noexcept;
  void DispatchSubmaps();
  void HandleSubmapReply(Reply reply);
  Reply RunSubmapCommand(int fd, const Command& command);
  bool CurrentTarget(const GaussianTarget& target) const;
  bool QueueSubmapCommand(Command command);
  void EndSubmapWork(bool retry);
  void RefreshRenderDemand();
  // True reserves this dispatch turn, including a retry after mailbox
  // contention.
  bool DispatchRender(const GaussianMapSnapshot& map);
  void HandleRenderReply(Reply reply);
  void StopRendering();
  bool DispatchFreeCamera(const GaussianMapSnapshot& map);
  void HandleFreeCameraReply(Reply reply);
  void StopFreeCamera();
  void TraceFreeCamera(const char* event, std::uint64_t request_id,
                       const char* detail) const;
  void TraceFreeCameraSync(const char* detail,
                           const GaussianMapSnapshot& map) const;
  void TraceFreeCameraWait(const char* reason);
  void TraceFreeCameraWork(const char* event, CommandKind kind) const;
  void RefreshEvaluationDemand();
  bool DispatchEvaluation(const GaussianMapSnapshot& map);
  void HandleEvaluationReply(const Reply& reply);
  void StopEvaluation();
  void WriteEvaluationStatus(
      const std::vector<GaussianEvaluationStatus>& states,
      const std::string& session_error = "") const;
  void SetRenderWait(const std::string& reason, std::uint64_t map_sequence);
  void ConfirmPreview(const std::shared_ptr<GaussianPreview>& preview,
                      Clock::time_point observed_at);
  bool SubmapsDrained() const;
  bool CanAcceptSubmapCandidate(const Command& command) const;
  bool FinalizationQuiescent() const;
  bool FinalizationRepairsComplete() const;
  void RecordFinalizationFailure(GaussianFinalizationResult& result) const;
  GaussianFinalizationResult FinalizeFailure() noexcept;
  void CloseSocket() noexcept;
  void HandleReply(Reply reply);
  void Dispatch();
  void Fail(const std::string& message) noexcept;
  void Invalidate();
  bool IsCurrent(std::uint64_t generation, std::uint64_t submap_id,
                 std::uint64_t pose_version) const;

  LivoSystem& system_;
  const CameraConfig camera_;
  const OnlineGaussianOptions options_;
  std::optional<GaussianHoldoutSplit> evaluation_split_;
  const std::string session_id_;
  std::optional<OnlineSubmap> submap_;
  std::shared_ptr<const Keyframe> latest_keyframe_;
  std::optional<Source> pending_, in_flight_;
  std::shared_ptr<GaussianPreview> candidate_;
  std::shared_ptr<const GaussianPreview> ready_, unsaved_;
  std::vector<std::uint64_t> remote_frame_ids_;
  std::optional<bool> decision_;
  std::uint64_t generation_ = 0, next_job_ = 1, remote_generation_ = 0;
  std::uint64_t status_sequence_ = 0, saved_status_sequence_ = 0;
  bool connected_ = false, remote_known_ = false, busy_ = false;
  bool awaiting_decision_ = false, failed_ = false, finished_ = false;
  std::string saved_preview_name_;
  OnlineGaussianStats stats_;

  // Persistent mode metadata stays on the owner thread; each command owns its
  // exact target. There is still only one worker, mailbox and in-flight task.
  GaussianMapIndex map_index_;
  std::optional<Command> submap_work_, candidate_command_;
  std::optional<GaussianTarget> remote_target_;
  std::shared_ptr<const GaussianMapSnapshot> map_to_ack_;
  std::optional<std::uint64_t> prune_asset_;
  std::uint64_t next_asset_ = 1, acknowledged_map_sequence_ = 0;
  int foreground_attempts_ = 0;
  int render_attempts_ = 0;
  bool render_sync_attempted_ = false;
  bool render_pending_ = false;
  std::uint64_t render_sequence_ = 0, render_skip_sequence_ = 0;
  std::string render_unavailable_reason_;
  Clock::time_point render_dispatched_at_;
  std::shared_ptr<const GaussianRender> latest_render_, unsaved_render_;
  GaussianRenderStats render_stats_;
  std::optional<GaussianFreeCameraRequest> pending_free_camera_;
  Clock::time_point free_camera_received_at_, free_camera_dispatched_at_;
  std::string_view free_camera_wait_reason_;
  std::uint64_t last_free_camera_request_id_ = 0;
  std::uint64_t last_free_camera_accepted_id_ = 0;
  std::uint64_t last_deferred_preview_id_ = 0;
  int free_camera_sync_attempts_ = 0;
  std::uint64_t free_camera_sync_pose_version_ = 0;
  bool free_camera_in_flight_ = false;
  bool free_camera_turn_ = true;
  std::shared_ptr<const GaussianFreeCameraResult> latest_free_camera_;
  std::optional<GaussianFreeCameraExpiry> free_camera_expiry_;
  GaussianFreeCameraStats free_camera_stats_;
  std::vector<GaussianEvaluationStatus> evaluation_status_;
  std::uint64_t evaluation_sequence_ = 0, evaluation_saved_sequence_ = 0;
  int evaluation_content_attempts_ = 0;
  bool evaluation_sync_attempted_ = false;
  bool evaluation_turn_ = true;
  bool foreground_started_ = false;
  bool finishing_ = false, published_since_work_ = false;
  bool checkpoint_needs_map_ = false;
  enum class FinalizationPhase { kNone, kQuiescing, kRepairing };
  FinalizationPhase finalization_phase_ = FinalizationPhase::kNone;
  Clock::time_point finalization_deadline_;
  std::optional<GaussianFinalizationResult> finalization_result_;
  std::atomic<bool> stop_acknowledged_{false};

  std::mutex mutex_;
  std::condition_variable condition_;
  std::optional<Command> command_;
  std::optional<Reply> reply_;
  enum class FailureOrigin { kNone, kOwner, kWorker };
  // The winning thread records its reason before publishing the origin.
  std::atomic<FailureOrigin> failure_origin_{FailureOrigin::kNone};
  std::string worker_error_;
  std::atomic<bool> stopping_{false};
  std::atomic<int> socket_fd_{-1};
  std::thread thread_;
  // Captured from checked replies by the worker. The owner reads it after join.
  std::shared_ptr<const GaussianMapSnapshot> last_confirmed_map_;
  // Only the worker owns and prunes these paths after creating the directory.
  std::deque<std::string> written_previews_;
  std::deque<std::string> written_renders_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_GAUSSIAN_ONLINE_GAUSSIAN_MAPPER_H_
