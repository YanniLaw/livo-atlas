#include "livo_atlas/optimization/pose_graph.h"

namespace livo_atlas {

PoseGraph::PoseGraph(PoseGraphOptions options) : optimizer_(options) {}

void PoseGraph::AddKeyframe(std::uint64_t id,
                            const RigidTransform& odom_from_body) {
  optimizer_.AddKeyframe(id, odom_from_body);
}

void PoseGraph::AddLoopConstraint(const LoopConstraint& constraint) {
  optimizer_.AddLoopConstraint(constraint);
}

PoseGraphResult PoseGraph::Optimize(const PoseSnapshot& current) const {
  return optimizer_.Optimize(current);
}

}  // namespace livo_atlas
