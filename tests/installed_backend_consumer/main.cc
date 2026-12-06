#include "livo_atlas/optimization/optimizer.h"

#include <cmath>
#include <cstddef>
#include <vector>

#if __has_include("livo_atlas/optimization/pose_graph.h")
#error "The installed SDK still contains the legacy PoseGraph header"
#endif

int main() {
  std::vector<livo_atlas::RigidTransform> raw(3);
  raw[1].translation.x() = 1;
  raw[2].translation.x() = 0.2;
  livo_atlas::Optimizer optimizer({});
  for (std::size_t i = 0; i < raw.size(); ++i) {
    optimizer.AddKeyframe(i, raw[i]);
  }
  optimizer.AddLoopConstraint({0, 2, {}, 0.01, 0.01});
  const auto snapshot =
      livo_atlas::MaterializePoseSnapshot({}, raw, raw.size());
  const auto result = optimizer.Optimize(snapshot);
  if (result.iteration_limit_reached || !std::isfinite(result.final_error) ||
      result.final_error >= result.initial_error ||
      result.update.optimized_frame_count != raw.size()) {
    return 1;
  }
  return 0;
}
