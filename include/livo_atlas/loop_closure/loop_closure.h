#ifndef LIVO_ATLAS_LOOP_CLOSURE_LOOP_CLOSURE_H_
#define LIVO_ATLAS_LOOP_CLOSURE_LOOP_CLOSURE_H_

#include "livo_atlas/loop_closure/loop_task.h"

namespace livo_atlas {

class LoopClosure {
 public:
  explicit LoopClosure(LoopAdmissionOptions options);
  LoopAdmissionResult Run(const LoopTask& task) const;

 private:
  const LoopAdmissionOptions options_;
};

// Uses only owned task data, committed assets and a private geometry cache.
LoopAdmissionResult RunLoopTask(const LoopTask& task,
                                const LoopAdmissionOptions& options);

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_LOOP_CLOSURE_LOOP_CLOSURE_H_
