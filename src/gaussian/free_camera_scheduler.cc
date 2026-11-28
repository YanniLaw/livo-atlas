#include "livo_atlas/gaussian/online_gaussian_mapper.h"

#include <algorithm>
#include <chrono>
#include <utility>

#include "gaussian/free_camera_protocol.h"
#include "livo_atlas/common/logging.h"

namespace livo_atlas {

bool OnlineGaussianMapper::RequestFreeCamera(
    const GaussianFreeCameraRequest& camera) noexcept {
  if (!options_.enabled || !options_.free_camera_enabled || failed_ ||
      finishing_ || finished_ ||
      finalization_phase_ != FinalizationPhase::kNone ||
      camera.request_id <= last_free_camera_request_id_ ||
      !IsValidGaussianFreeCameraRequest(camera))
    return false;
  ++free_camera_stats_.requested;
  if (pending_free_camera_) ++free_camera_stats_.coalesced;
  pending_free_camera_ = camera;
  free_camera_received_at_ = Clock::now();
  last_free_camera_request_id_ = camera.request_id;
  return true;
}

bool OnlineGaussianMapper::DispatchFreeCamera(const GaussianMapSnapshot& map) {
  if (!pending_free_camera_ || failed_ || finishing_ || finished_ ||
      finalization_phase_ != FinalizationPhase::kNone || !map.map_sequence ||
      Clock::now() - free_camera_dispatched_at_ < options_.free_camera_interval)
    return false;
  if (pending_free_camera_->parent_frame != map.parent_frame) {
    if (map.parent_frame == PoseFrame::kMap) {
      // An odom camera can no longer name the current map frame.
      pending_free_camera_.reset();
      ++free_camera_stats_.wrong_frame;
    }
    return false;
  }
  const bool resident = std::any_of(
      map.entries.begin(), map.entries.end(),
      [](const auto& entry) { return entry.resident; });
  const bool content = pending_ || map_index_.NextRepair() ||
      (resident && (!remote_target_ ||
                    remote_target_->pose_version != map.pose_version));
  if (unsaved_ || (content && render_attempts_ < 2)) return false;
  const auto poses = map_index_.GetPoseSnapshot();
  if (!poses) return false;
  auto sources = CollectFreeCameraSources(map, *poses);
  if (sources.empty()) return false;
  Command command;
  if (map.map_sequence != acknowledged_map_) {
    if (free_camera_sync_attempted_ && content) {
      render_attempts_ = 0;
      free_camera_sync_attempted_ = false;
      return false;
    }
    command.kind = CommandKind::kWriteMap;
    command.map = std::make_shared<GaussianMapSnapshot>(map);
    if (QueueSubmapCommand(std::move(command)))
      free_camera_sync_attempted_ = true;
    return true;
  }
  command.kind = CommandKind::kFreeCamera;
  command.free_camera_request = pending_free_camera_;
  command.free_camera_sources = std::move(sources);
  command.free_camera_map_sequence = map.map_sequence;
  command.pose_version = map.pose_version;
  command.source.observed_at = free_camera_received_at_;
  QueueSubmapCommand(std::move(command));
  return true;
}

void OnlineGaussianMapper::HandleFreeCameraReply(Reply reply) {
  free_camera_in_flight_ = false;
  if (failed_ || finishing_ || finished_ ||
      finalization_phase_ != FinalizationPhase::kNone ||
      !IsCurrentFreeCameraReply(*reply.free_camera, map_index_.sequence(),
                                map_index_.frontier(),
                                last_free_camera_accepted_id_)) {
    ++free_camera_stats_.stale;
    return;
  }
  if (reply.kind == ReplyKind::kFreeCameraError) {
    ++free_camera_stats_.failed;
    LOG_FIRST_N(WARNING, 5) << "Gaussian free camera failed: " << reply.detail;
    return;
  }
  reply.free_camera->latency_seconds = std::chrono::duration<double>(
      Clock::now() - reply.command.source.observed_at).count();
  last_free_camera_accepted_id_ = reply.free_camera->camera.request_id;
  ++free_camera_stats_.accepted;
  latest_free_camera_ = std::move(reply.free_camera);
}

void OnlineGaussianMapper::StopFreeCamera() {
  pending_free_camera_.reset();
  latest_free_camera_.reset();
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
