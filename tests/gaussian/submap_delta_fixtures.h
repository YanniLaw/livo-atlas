#ifndef LIVO_ATLAS_TESTS_GAUSSIAN_SUBMAP_DELTA_FIXTURES_H_
#define LIVO_ATLAS_TESTS_GAUSSIAN_SUBMAP_DELTA_FIXTURES_H_

#include <memory>
#include <utility>
#include <vector>

#include "livo_atlas/gaussian/gaussian_map_index.h"

namespace livo_atlas::test {

inline OnlineSubmapDelta MakeAppendDelta(
    const PoseSnapshot& poses, std::vector<OnlineSubmap> revisions,
    std::shared_ptr<const Keyframe> keyframe = {}) {
  const auto& tail = poses.poses.back();
  if (!keyframe) {
    auto frame = std::make_shared<Keyframe>();
    frame->id = tail.id;
    keyframe = std::move(frame);
  }
  return {std::move(keyframe), std::move(revisions), poses.frontier(), {}, {},
          tail.parent_from_body()};
}

inline OnlineSubmapDelta MakePoseDelta(
    std::shared_ptr<const PoseSnapshot> poses) {
  const auto frontier = poses->frontier();
  return {{}, {}, frontier, std::move(poses), {}, {}};
}

inline void ObserveIndex(GaussianMapIndex& index, const PoseSnapshot& poses,
                         std::vector<OnlineSubmap> revisions = {}) {
  if (poses.version != index.frontier().version) {
    index.ObserveDelta(MakePoseDelta(std::make_shared<PoseSnapshot>(poses)));
  } else if (poses.frame_count > index.frontier().frame_count) {
    index.ObserveDelta(MakeAppendDelta(poses, std::move(revisions)));
  } else {
    index.ObserveDelta({{}, std::move(revisions), poses.frontier(), {}, {}, {}});
  }
}

}  // namespace livo_atlas::test

#endif  // LIVO_ATLAS_TESTS_GAUSSIAN_SUBMAP_DELTA_FIXTURES_H_
