#ifndef LIVO_ATLAS_ROS_COMMON_SLAM_STATUS_MESSAGES_H_
#define LIVO_ATLAS_ROS_COMMON_SLAM_STATUS_MESSAGES_H_

#include <chrono>
#include <ratio>
#include <string>
#include <utility>

#include "livo_atlas/core/livo_system.h"

namespace livo_atlas::ros_detail {

inline const char* SyncWaitName(SyncWaitReason reason) {
  switch (reason) {
    case SyncWaitReason::kNone:
      return "none";
    case SyncWaitReason::kLidar:
      return "lidar";
    case SyncWaitReason::kImu:
      return "imu";
    case SyncWaitReason::kImage:
      return "image";
    case SyncWaitReason::kLidarCoverage:
      return "lidar_coverage";
    case SyncWaitReason::kImuCoverage:
      return "imu_coverage";
  }
  return "unknown";
}

inline const char* LoopStateName(LoopState state) {
  switch (state) {
    case LoopState::kDisabled:
      return "disabled";
    case LoopState::kDetecting:
      return "detecting";
    case LoopState::kOptimizing:
      return "optimizing";
    case LoopState::kBudgetReached:
      return "budget_reached";
    case LoopState::kFailed:
      return "failed";
  }
  return "unknown";
}

template <typename Array, typename Stamp>
Array MakeSlamStatusMessage(const SlamStatus& state, const Stamp& stamp) {
  Array message;
  message.header.stamp = stamp;
  using Diagnostic = typename decltype(message.status)::value_type;
  auto& status = message.status.emplace_back();
  status.name = "livo_atlas/slam";
  if (state.failed) {
    status.level = Diagnostic::ERROR;
    status.message = "SLAM failed";
  } else if (state.loop_state == LoopState::kBudgetReached) {
    status.level = Diagnostic::WARN;
    status.message = "Loop closure budget reached";
  } else {
    status.level = Diagnostic::OK;
    status.message = "SLAM active";
  }
  const auto add = [&](const char* key, std::string value) {
    auto& field = status.values.emplace_back();
    field.key = key;
    field.value = std::move(value);
  };
  const auto frontier = state.pose_frontier.value_or(PoseFrontier{});
  const auto wait =
      std::chrono::duration<double, std::milli>(state.oldest_backend_wait);
  add("sync_wait", SyncWaitName(state.wait_reason));
  add("loop_state", LoopStateName(state.loop_state));
  add("pending_keyframes", std::to_string(state.pending_keyframes));
  add("oldest_backend_wait_ms", std::to_string(wait.count()));
  add("pose_version", std::to_string(frontier.version));
  add("frame_count", std::to_string(frontier.frame_count));
  add("lidar_rollback_rejections",
      std::to_string(state.lidar_rollback_rejections));
  return message;
}

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_SLAM_STATUS_MESSAGES_H_
