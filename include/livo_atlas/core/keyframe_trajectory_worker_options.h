#ifndef LIVO_ATLAS_CORE_KEYFRAME_TRAJECTORY_WORKER_OPTIONS_H_
#define LIVO_ATLAS_CORE_KEYFRAME_TRAJECTORY_WORKER_OPTIONS_H_

namespace livo_atlas {

struct KeyframeTrajectoryWorkerOptions {
  bool enabled = false;
  double max_frequency_hz = 1;
  int max_keyframes = 20000;
};

void ValidateKeyframeTrajectoryWorkerOptions(
    const KeyframeTrajectoryWorkerOptions& options);

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_CORE_KEYFRAME_TRAJECTORY_WORKER_OPTIONS_H_
