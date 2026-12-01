#ifndef LIVO_ATLAS_LOOP_CLOSURE_LOOP_TASK_H_
#define LIVO_ATLAS_LOOP_CLOSURE_LOOP_TASK_H_

#include <cstdint>
#include <exception>
#include <optional>
#include <vector>

#include "livo_atlas/io/keyframe_read_view.h"
#include "livo_atlas/loop_closure/loop_admission.h"

namespace livo_atlas {

struct LoopTask {
  std::uint64_t task_id = 0;
  LoopAdmissionInput input;
  std::vector<double> timestamps;
  KeyframeReadView frames;
};

struct LoopTaskResult {
  LoopTask task;
  std::optional<LoopAdmissionResult> admission;
  std::exception_ptr error;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_LOOP_CLOSURE_LOOP_TASK_H_
