#include <algorithm>
#include <chrono>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/gaussian/free_camera_protocol.h"
#include "livo_atlas/gaussian/online_gaussian_mapper.h"

namespace livo_atlas {
namespace {

auto SteadyMicros() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

void OnlineGaussianMapper::TraceFreeCamera(const char* event,
                                           std::uint64_t request_id,
                                           const char* detail) const {
  VLOG(1) << "livo_atlas camera trace: steady_us=" << SteadyMicros()
          << " event=" << event << " request=" << request_id
          << " detail=" << detail;
}

void OnlineGaussianMapper::TraceFreeCameraSync(
    const char* detail, const GaussianMapSnapshot& map) const {
  VLOG(1) << "livo_atlas camera trace: steady_us=" << SteadyMicros()
          << " event=map_sync request=" << pending_free_camera_->request_id
          << " detail=" << detail << " map_sequence=" << map.map_sequence
          << " acknowledged_map=" << acknowledged_map_sequence_
          << " pose_version=" << map.pose_version
          << " attempts=" << free_camera_sync_attempts_;
}

void OnlineGaussianMapper::TraceFreeCameraWait(const char* reason) {
  if (!VLOG_IS_ON(1) || free_camera_wait_reason_ == reason) return;
  free_camera_wait_reason_ = reason;
  TraceFreeCamera("wait", pending_free_camera_->request_id, reason);
}

void OnlineGaussianMapper::TraceFreeCameraWork(const char* event,
                                               CommandKind kind) const {
  if (!options_.free_camera_enabled || !VLOG_IS_ON(1)) return;
  const char* detail = "maintenance";
  switch (kind) {
    case CommandKind::kView:
      detail = "train";
      break;
    case CommandKind::kActivate:
      detail = "activate";
      break;
    case CommandKind::kDecision:
      detail = "decision";
      break;
    case CommandKind::kSave:
      detail = "save";
      break;
    case CommandKind::kCheckpoint:
      detail = "checkpoint";
      break;
    case CommandKind::kPrune:
      detail = "prune";
      break;
    case CommandKind::kWriteMap:
      detail = "write_map";
      break;
    case CommandKind::kMapCommitted:
      detail = "commit_map";
      break;
    case CommandKind::kStatus:
      detail = "status";
      break;
    case CommandKind::kFreeCamera:
      detail = "camera";
      break;
    case CommandKind::kRender:
      detail = "joint_render";
      break;
    case CommandKind::kSaveRender:
      detail = "save_render";
      break;
    case CommandKind::kEvaluate:
      detail = "evaluate";
      break;
    case CommandKind::kEvaluationStatus:
      detail = "evaluation_status";
      break;
    case CommandKind::kReset:
      break;
  }
  TraceFreeCamera(event, 0, detail);
}

bool OnlineGaussianMapper::RequestFreeCamera(
    const GaussianFreeCameraRequest& camera) noexcept {
  if (!options_.enabled || !options_.free_camera_enabled || failed_ ||
      finishing_ || finished_ ||
      finalization_phase_ != FinalizationPhase::kNone ||
      camera.request_id <= last_free_camera_request_id_ ||
      !IsValidGaussianFreeCameraRequest(camera))
    return false;
  ++free_camera_stats_.requested;
  if (pending_free_camera_) {
    ++free_camera_stats_.coalesced;
    TraceFreeCamera("drop", pending_free_camera_->request_id, "coalesced");
  }
  pending_free_camera_ = camera;
  free_camera_expiry_.reset();
  free_camera_received_at_ = Clock::now();
  free_camera_wait_reason_ = {};
  last_free_camera_request_id_ = camera.request_id;
  TraceFreeCamera("request", camera.request_id, "queued");
  return true;
}

bool OnlineGaussianMapper::DispatchFreeCamera(const GaussianMapSnapshot& map) {
  if (!pending_free_camera_ || failed_ || finishing_ || finished_ ||
      finalization_phase_ != FinalizationPhase::kNone)
    return false;
  if (!map.map_sequence) {
    TraceFreeCameraWait("no_map");
    return false;
  }
  if (Clock::now() - free_camera_dispatched_at_ < options_.free_camera_interval) {
    TraceFreeCameraWait("interval");
    return false;
  }
  if (pending_free_camera_->parent_frame != map.parent_frame) {
    if (map.parent_frame == PoseFrame::kMap) {
      // An odom camera can no longer name the current map frame.
      TraceFreeCamera("drop", pending_free_camera_->request_id, "wrong_frame");
      pending_free_camera_.reset();
      ++free_camera_stats_.wrong_frame;
    } else {
      TraceFreeCameraWait("parent_frame");
    }
    return false;
  }
  const bool resident = std::any_of(
      map.entries.begin(), map.entries.end(),
      [](const auto& entry) { return entry.resident; });
  const bool content = pending_ || map_index_.NextRepair() ||
      (resident && (!remote_target_ ||
                    remote_target_->pose_version != map.pose_version));
  // Joint render and evaluation share this counter. Keep their two-turn
  // opportunity when either job may compete with the camera.
  const bool shares_render_turns =
      options_.joint_render_enabled || options_.online_evaluation_enabled;
  const int content_attempts = shares_render_turns ? 2 : 1;
  if (content && render_attempts_ < content_attempts) {
    TraceFreeCameraWait("content");
    return false;
  }
  const auto poses = map_index_.GetPoseSnapshot();
  if (!poses) return false;
  auto sources = CollectFreeCameraSources(map, *poses);
  if (sources.empty()) {
    TraceFreeCameraWait("no_sources");
    return false;
  }
  Command command;
  if (map.map_sequence != acknowledged_map_sequence_) {
    TraceFreeCameraWait("map_sync");
    // Acknowledgement can trail a new keyframe even within one pose version.
    // Bound the extra write by the content turn so coalescing cannot renew it.
    constexpr int kMaxSyncAttempts = 2;
    const bool can_resync = !shares_render_turns &&
                            map.pose_version == free_camera_sync_pose_version_;
    const int sync_budget = can_resync ? kMaxSyncAttempts : 1;
    if ((content || unsaved_) && free_camera_sync_attempts_ >= sync_budget) {
      TraceFreeCameraSync("yield", map);
      // A pending preview must also make progress under continuous map updates.
      if (!unsaved_) {
        render_attempts_ = 0;
        free_camera_sync_attempts_ = 0;
      }
      return false;
    }
    command.kind = CommandKind::kWriteMap;
    command.map = std::make_shared<GaussianMapSnapshot>(map);
    if (QueueSubmapCommand(std::move(command))) {
      free_camera_sync_attempts_ =
          std::min(kMaxSyncAttempts, free_camera_sync_attempts_ + 1);
      free_camera_sync_pose_version_ = map.pose_version;
      TraceFreeCameraSync("queued", map);
    }
    return true;
  }
  command.kind = CommandKind::kFreeCamera;
  command.free_camera_request = pending_free_camera_;
  command.free_camera_sources = std::move(sources);
  command.free_camera_map_sequence = map.map_sequence;
  command.pose_version = map.pose_version;
  command.source.observed_at = free_camera_received_at_;
  const auto request_id = pending_free_camera_->request_id;
  if (QueueSubmapCommand(std::move(command))) {
    TraceFreeCamera("dispatch", request_id, "camera");
    if (unsaved_) {
      last_deferred_preview_id_ = unsaved_->job_id;
      VLOG(1) << "livo_atlas camera preview turn: steady_us=" << SteadyMicros()
              << " request=" << request_id << " preview=" << unsaved_->job_id
              << " map_sequence=" << map.map_sequence
              << " acknowledged_map=" << acknowledged_map_sequence_
              << " pose_version=" << map.pose_version;
    }
  } else {
    TraceFreeCameraWait("mailbox");
  }
  return true;
}

void OnlineGaussianMapper::HandleFreeCameraReply(Reply reply) {
  free_camera_in_flight_ = false;
  const auto& result = *reply.free_camera;
  const auto request_id = result.camera.request_id;
  const auto frontier = map_index_.frontier();
  const auto map_sequence = map_index_.sequence();
  const bool live = !failed_ && !finishing_ && !finished_ &&
                    finalization_phase_ == FinalizationPhase::kNone;
  if (!live ||
      !IsCurrentFreeCameraReply(result, map_sequence, frontier,
                                last_free_camera_accepted_id_)) {
    ++free_camera_stats_.stale;
    TraceFreeCamera("reply", request_id, "stale");
    if (live && reply.kind == ReplyKind::kFreeCameraRendered &&
        request_id == last_free_camera_request_id_ &&
        request_id > last_free_camera_accepted_id_ &&
        result.map_sequence != map_sequence &&
        result.pose_version == frontier.version &&
        result.camera.parent_frame == frontier.parent_frame) {
      free_camera_expiry_ =
          GaussianFreeCameraExpiry{request_id, frontier.version};
    }
    return;
  }
  if (reply.kind == ReplyKind::kFreeCameraError) {
    ++free_camera_stats_.failed;
    TraceFreeCamera("reply", request_id, "failed");
    LOG_FIRST_N(WARNING, 5) << "Gaussian free camera failed: " << reply.detail;
    return;
  }
  reply.free_camera->latency_seconds = std::chrono::duration<double>(
      Clock::now() - reply.command.source.observed_at).count();
  last_free_camera_accepted_id_ = reply.free_camera->camera.request_id;
  ++free_camera_stats_.accepted;
  TraceFreeCamera("reply", request_id, "accepted");
  latest_free_camera_ = std::move(reply.free_camera);
}

void OnlineGaussianMapper::StopFreeCamera() {
  if (pending_free_camera_)
    TraceFreeCamera("drop", pending_free_camera_->request_id, "stopped");
  pending_free_camera_.reset();
  latest_free_camera_.reset();
  free_camera_expiry_.reset();
}

std::optional<GaussianFreeCameraExpiry>
OnlineGaussianMapper::TakeFreeCameraExpiry() noexcept {
  auto expiry = std::exchange(free_camera_expiry_, std::nullopt);
  if (expiry && expiry->pose_version == map_index_.frontier().version)
    return expiry;
  return std::nullopt;
}

std::shared_ptr<const GaussianFreeCameraResult>
OnlineGaussianMapper::GetLatestFreeCamera() const {
  if (failed_ || finishing_ || finished_ || !latest_free_camera_ ||
      finalization_phase_ != FinalizationPhase::kNone ||
      latest_free_camera_->map_sequence != map_index_.sequence() ||
      latest_free_camera_->pose_version != map_index_.frontier().version)
    return nullptr;
  return latest_free_camera_;
}

GaussianFreeCameraStats OnlineGaussianMapper::GetFreeCameraStats() const {
  return free_camera_stats_;
}

}  // namespace livo_atlas
