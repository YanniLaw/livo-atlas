#ifndef LIVO_ATLAS_CORE_ONLINE_SUBMAP_UPDATE_H_
#define LIVO_ATLAS_CORE_ONLINE_SUBMAP_UPDATE_H_

#include <memory>
#include <optional>
#include <vector>

#include "livo_atlas/mapping/keyframe.h"
#include "livo_atlas/mapping/submap_pose_change.h"

namespace livo_atlas {
// An owning notification of a committed change. An append includes its
// resolved pose and a pose commit includes the full snapshot.
// Consumers retain values or shared pointers beyond the callback and treat
// shared image and point-cloud assets as read-only.
struct OnlineSubmapDelta {
  std::shared_ptr<const Keyframe> keyframe;
  std::vector<OnlineSubmap> revisions;
  PoseFrontier frontier;
  std::shared_ptr<const PoseSnapshot> poses;
  std::vector<SubmapPoseChange> pose_changes;
  std::optional<RigidTransform> appended_pose = std::nullopt;
};
}  // namespace livo_atlas
#endif  // LIVO_ATLAS_CORE_ONLINE_SUBMAP_UPDATE_H_
