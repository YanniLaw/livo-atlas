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
  SyncStatus status;
  bool more_work;
};

SensorDispatcher::MeasurementCallback MakeMeasurementCallback(
    LivoSystem& system);

// Dispatch a bounded batch and perform at most one frontend update.
ProcessingStep ProcessSensors(SensorDispatcher& input, LivoSystem& system,
                              const LivoSystem::ResultCallback& result);

// Stop the subscription callbacks before draining.
void DrainSensors(SensorDispatcher& input, LivoSystem& system);

enum class ProcessingEvent { kSensor, kBackend, kImu };

struct ProcessingCallbacks {
  LivoSystem::ResultCallback result;
  std::function<void(const PropagationResult&)> publish_imu;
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
  std::bitset<3> pending_;
  bool stop_ = false;
};

// Owns the system until Stop or a processing exception. Provide the optional
// callbacks only for enabled work. With a steady IMU timer disabled,
// propagation is driven by kImu notifications.
void RunProcessing(SensorDispatcher& input, LivoSystem& system,
                   ProcessingEvents& events,
                   const ProcessingCallbacks& callbacks,
                   bool steady_imu_timer);

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_PROCESSING_H_
