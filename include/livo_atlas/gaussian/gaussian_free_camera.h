#ifndef LIVO_ATLAS_GAUSSIAN_GAUSSIAN_FREE_CAMERA_H_
#define LIVO_ATLAS_GAUSSIAN_GAUSSIAN_FREE_CAMERA_H_

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "livo_atlas/gaussian/gaussian_map.h"

namespace livo_atlas {

struct GaussianFreeCameraRequest {
  std::uint64_t request_id = 0;
  PoseFrame parent_frame = PoseFrame::kOdom;
  int width = 0;
  int height = 0;
  Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
  RigidTransform camera_from_parent;
};

bool IsValidGaussianFreeCameraRequest(
    const GaussianFreeCameraRequest& camera) noexcept;

struct GaussianFreeCameraResult {
  GaussianFreeCameraRequest camera;
  std::uint64_t map_sequence = 0;
  std::uint64_t pose_version = 0;
  std::vector<std::uint64_t> selected_ids;
  std::vector<std::uint8_t> rgb;
  int gaussian_count = 0;
  int covered_pixels = 0;
  double selection_seconds = 0;
  double render_seconds = 0;
  double worker_seconds = 0;
  double latency_seconds = 0;
  std::uint64_t gpu_peak_allocated_bytes = 0;
};

// A render discarded after the map advanced within its pose version.
struct GaussianFreeCameraExpiry {
  std::uint64_t request_id = 0;
  std::uint64_t pose_version = 0;
};

struct GaussianFreeCameraStats {
  std::uint64_t requested = 0;
  std::uint64_t coalesced = 0;
  std::uint64_t submitted = 0;
  std::uint64_t accepted = 0;
  std::uint64_t stale = 0;
  std::uint64_t failed = 0;
  std::uint64_t wrong_frame = 0;
};

struct GaussianFreeCameraSource {
  GaussianContentId content;
  // Zero denotes the immutable resident confirmation held by the worker.
  std::uint64_t asset_id = 0;
  int gaussian_count = 0;
  RigidTransform parent_from_submap;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_GAUSSIAN_GAUSSIAN_FREE_CAMERA_H_
