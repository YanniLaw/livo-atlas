#ifndef LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
#define LIVO_ATLAS_ROS_COMMON_PROCESSING_H_

#include <bitset>
#include <condition_variable>
#include <functional>
#include <mutex>

#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros_common/sensor_dispatcher.h"

namespace livo_atlas::ros_detail {

struct ProcessingStep {
  SyncStatus sync_status;
  bool needs_sensor_step;
};

SensorDispatcher::MeasurementCallback MakeMeasurementCallback(
    LivoSystem& system);

// Dispatch a bounded batch and perform at most one frontend update.
ProcessingStep ProcessSensors(
    SensorDispatcher& dispatcher, LivoSystem& system,
    const LivoSystem::ResultCallback& on_frontend_result);

// Stop the subscription callbacks before draining.
void DrainSensors(SensorDispatcher& dispatcher, LivoSystem& system);

enum class ProcessingEvent {
  kSensorReady,
  kBackendReady,
  kImuPropagationDue,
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
  friend void RunProcessing(SensorDispatcher&, LivoSystem&, ProcessingEvents&,
                            const ProcessingCallbacks&, bool);

  std::mutex mutex_;
  std::condition_variable condition_;
  std::bitset<3> pending_events_;
  bool stop_requested_ = false;
};

// Owns the system until Stop or a processing exception. Provide the optional
// callbacks only for enabled work. The steady clock schedules IMU propagation
// when selected. Otherwise, kImuPropagationDue events drive propagation.
void RunProcessing(SensorDispatcher& dispatcher, LivoSystem& system,
                   ProcessingEvents& events,
                   const ProcessingCallbacks& callbacks,
                   bool use_steady_imu_clock);

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
