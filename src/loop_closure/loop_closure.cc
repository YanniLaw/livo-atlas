#include "livo_atlas/loop_closure/loop_closure.h"

#include <utility>

#include "livo_atlas/loop_closure/loop_query.h"

namespace livo_atlas {

LoopClosure::LoopClosure(LoopAdmissionOptions options)
    : options_(std::move(options)) {}

LoopAdmissionResult LoopClosure::Run(const LoopTask& task) const {
  return RunLoopQuery(task, options_);
}

LoopAdmissionResult RunLoopTask(const LoopTask& task,
                                const LoopAdmissionOptions& options) {
  return LoopClosure(options).Run(task);
}

}  // namespace livo_atlas
