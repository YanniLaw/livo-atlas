#include "livo_atlas/core/map_view.h"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "livo_atlas/io/keyframe_store.h"
#include "livo_atlas/io/loop_closure_store.h"
#include "livo_atlas/io/online_submap_store.h"

namespace livo_atlas {
namespace {

GeometryMapper::CloudReader MakeCloudReader(
    const std::shared_ptr<const MapView>& view, int max_points) {
  if (!view || !view->poses) {
    throw std::invalid_argument("Map reader requires a pose snapshot");
  }
  if (view->keyframes.frame_count() != view->poses->frame_count) {
    throw std::invalid_argument("Map keyframe and pose counts differ");
  }
  return [keyframes = view->keyframes, max_points](std::uint64_t id) {
    return keyframes.ReadBodyCloud(id, max_points);
  };
}

}  // namespace

std::shared_ptr<const MapView> OpenMap(
    const std::filesystem::path& keyframe_directory) {
  namespace fs = std::filesystem;

  const auto directory = fs::canonical(keyframe_directory);
  const KeyframeStore keyframes(directory);
  const OnlineSubmapStore store(directory / "online_submaps", keyframes);
  const auto frame_count = keyframes.ids().size();
  if (store.indexed_frame_count() != frame_count) {
    throw std::invalid_argument("Map has unindexed keyframes");
  }

  std::vector<OnlineSubmap> submaps;
  submaps.reserve(store.size());
  for (std::uint64_t id = 0; id < store.size(); ++id) {
    auto submap = store.Read(id);
    if (submap.state != OnlineSubmapState::kSealed) {
      throw std::invalid_argument("Map has an active submap");
    }
    submaps.push_back(std::move(submap));
  }

  const auto version = store.latest_pose_version();
  if (fs::exists(directory / "loop_closure")) {
    const auto report = InspectLoopDataset(directory);
    if (report.status != LoopRecoveryStatus::kConsistent ||
        report.committed_version != version) {
      throw std::invalid_argument("Loop archive is incomplete or inconsistent");
    }
  }

  auto poses =
      version == 0 ? store.ReadPoseSnapshot(0)
                   : store.MaterializePoseSnapshot(version, frame_count);
  return std::make_shared<const MapView>(
      MapView{keyframes.calibration(), keyframes.CaptureReadView(),
              std::move(submaps),
              std::make_shared<const PoseSnapshot>(std::move(poses))});
}

MapReader::MapReader(std::shared_ptr<const MapView> view,
                     GeometryOptions options)
    : mapper_(options, MakeCloudReader(view, options.max_points_per_keyframe)) {
  const auto& submaps = view->submaps;
  mapper_.Update(submaps, view->poses);
  const auto covered =
      submaps.empty() ? 0 : submaps.back().primary.keyframe_ids.back() + 1;
  if (covered != view->poses->frame_count) {
    throw std::invalid_argument("Map membership does not cover the poses");
  }
}

GeometrySubmap MapReader::ReadSubmap(std::uint64_t id) {
  return mapper_.GetSubmap(id);
}

}  // namespace livo_atlas
