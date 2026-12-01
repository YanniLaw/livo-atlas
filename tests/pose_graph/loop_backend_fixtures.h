#ifndef LIVO_ATLAS_TESTS_POSE_GRAPH_LOOP_BACKEND_FIXTURES_H_
#define LIVO_ATLAS_TESTS_POSE_GRAPH_LOOP_BACKEND_FIXTURES_H_

#include <exception>
#include <memory>
#include <stdexcept>
#include <utility>

#include "core/fixtures.h"
#include "livo_atlas/io/online_submap_store.h"
#include "livo_atlas/pose_graph/loop_backend.h"
#include "loop_closure/loop_dataset_fixtures.h"

namespace livo_atlas {

// Test-only access: real committed assets and notifications, with a barrier
// around the real runner. Production callers cannot replace admission.
class LoopBackendTestPeer {
 public:
  static void FailCompletedSystem(LivoSystem& system) {
    system.RecordFailure(std::make_exception_ptr(
        std::runtime_error("Terminal backend storage failure")));
  }

  static std::unique_ptr<LoopBackend> Create(LivoSystem& system,
                                             LoopAdmissionOptions options,
                                             LoopTaskRunner runner) {
    return std::unique_ptr<LoopBackend>(
        new LoopBackend(system, std::move(options), std::move(runner)));
  }

  static void InstallManaged(LivoSystem& system, LoopAdmissionOptions options,
                             LoopTaskRunner runner) {
    system.EnableLoops(options, std::move(runner), nullptr);
    system.options_.loop_closure = std::move(options);
  }

  static void Append(LivoSystem& system, Keyframe frame) {
    Enqueue(system, std::move(frame));
    FlushKeyframes(system);
  }

  static void Enqueue(LivoSystem& system, Keyframe frame) {
    system.CheckInputOpen();
    if (frame.id != system.next_keyframe_id_)
      throw std::invalid_argument("Fixture frame is not the next keyframe ID");
    system.AppendKeyframe(std::make_shared<const Keyframe>(std::move(frame)));
  }

  static void FlushKeyframes(LivoSystem& system) {
    system.WaitForKeyframes();
  }
};

namespace loop_test {
inline SystemOptions OnlineOptions() {
  auto options = test::Options(FrontendMode::kLidarOnly);
  options.num_background_threads = 1;
  options.keyframes.enabled = options.submaps.enabled = true;
  options.submaps.max_keyframes = 1;
  options.submap_mode = SubmapMode::kOnline;
  options.online_submaps.support_keyframes = 0;
  return options;
}

inline LoopTask CaptureTask(LivoSystem& system, std::uint64_t query_id,
                            std::vector<AcceptedLoop> history = {}) {
  auto view = system.GetKeyframeReadView();
  KeyframeStore frames(view.directory());
  OnlineSubmapStore store(view.directory() / "online_submaps", frames);
  LoopAdmissionInput input;
  input.query_id = query_id;
  input.poses = *system.GetPoseSnapshot();
  input.accepted_loops = std::move(history);
  std::vector<double> times;
  for (std::uint64_t id = 0; id < view.frame_count(); ++id) {
    input.raw_poses.push_back(view.ReadRawBodyPose(id));
    times.push_back(view.ReadTimestamp(id));
  }
  for (std::uint64_t id = 0; id < store.size(); ++id) {
    auto group = store.Read(id);
    if (group.state != OnlineSubmapState::kSealed) break;
    input.submaps.push_back(
        {group, times.at(group.primary.keyframe_ids.front()),
         times.at(group.primary.keyframe_ids.back()),
         input.poses.poses.at(group.primary.anchor_keyframe_id).map_from_body,
         input.poses.version, input.poses.frame_count,
         input.poses.optimized_frame_count});
  }
  return {1, std::move(input), std::move(times), std::move(view)};
}
}  // namespace loop_test
}  // namespace livo_atlas

#endif  // LIVO_ATLAS_TESTS_POSE_GRAPH_LOOP_BACKEND_FIXTURES_H_
