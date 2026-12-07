#ifndef LIVO_ATLAS_LOOP_CLOSURE_LOOP_CLOSURE_H_
#define LIVO_ATLAS_LOOP_CLOSURE_LOOP_CLOSURE_H_

#include "livo_atlas/loop_closure/loop_task.h"

namespace livo_atlas {

class LoopClosure {
 public:
  explicit LoopClosure(LoopAdmissionOptions options);
  // Uses owned task data, committed assets and a private geometry cache.
  LoopAdmissionResult Run(const LoopTask& task) const;

 private:
  const LoopAdmissionOptions options_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_LOOP_CLOSURE_LOOP_CLOSURE_H_
