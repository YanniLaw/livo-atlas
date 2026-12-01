#ifndef LIVO_ATLAS_CORE_LOOP_CLOSURE_OPTIONS_H_
#define LIVO_ATLAS_CORE_LOOP_CLOSURE_OPTIONS_H_

#include "livo_atlas/core/parameter_reader.h"
#include "livo_atlas/loop_closure/loop_admission.h"

namespace livo_atlas {

LoopAdmissionOptions ReadLoopClosureOptions(ParameterReader& reader);

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_CORE_LOOP_CLOSURE_OPTIONS_H_
