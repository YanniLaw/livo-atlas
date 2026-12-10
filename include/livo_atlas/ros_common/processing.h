#ifndef LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
#define LIVO_ATLAS_ROS_COMMON_PROCESSING_H_

#include <bitset>
#include <condition_variable>
#include <functional>
#include <mutex>

#include "livo_atlas/core/livo_system.h"

namespace livo_atlas::ros_detail {

enum class ProcessingEvent {
  kSensorReady,
  kBackendReady,
};

struct ProcessingCallbacks {
  LivoSystem::ResultCallback on_frontend_result;
  std::function<void(const PropagationResult&)> on_imu_propagation;
  std::function<void()> poll_outputs;
};

class ProcessingEvents {
 public:
  void Notify(ProcessingEvent event);
  void Stop();

 private:
  friend void RunProcessing(LivoSystem&, ProcessingEvents&,
                            const ProcessingCallbacks&);

  std::mutex mutex_;
  std::condition_variable condition_;
  std::bitset<2> pending_events_;
  bool stop_requested_ = false;
};

// Owns the system until Stop or a processing exception. IMU propagation
// follows sensor processing so it can use newly admitted samples and estimates.
void RunProcessing(LivoSystem& system, ProcessingEvents& events,
                   const ProcessingCallbacks& callbacks);

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
