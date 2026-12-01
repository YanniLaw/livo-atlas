#include <type_traits>

#include "livo_atlas/backend/loop_task.h"

// Existing SDK clients can construct both classes from this header alone.
static_assert(std::is_constructible_v<livo_atlas::LoopClosure,
                                      livo_atlas::LoopAdmissionOptions>);
static_assert(std::is_constructible_v<livo_atlas::PoseGraph,
                                      livo_atlas::PoseGraphOptions>);
