#include "livo_atlas/ros_common/processing.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <utility>

namespace livo_atlas::ros_detail {
namespace {

constexpr auto kImuPropagationInterval = std::chrono::milliseconds(4);
constexpr auto kOutputPollInterval = std::chrono::milliseconds(1);

std::size_t EventIndex(ProcessingEvent event) {
  return static_cast<std::size_t>(event);
}

}  // namespace

void ProcessingEvents::Notify(ProcessingEvent event) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    pending_events_.set(EventIndex(event));
  }
  condition_.notify_one();
}

void ProcessingEvents::Stop() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stop_requested_ = true;
  }
  condition_.notify_one();
}

void RunProcessing(LivoSystem& system, ProcessingEvents& events,
                   const ProcessingCallbacks& callbacks,
                   bool use_steady_imu_clock) {
  using Clock = std::chrono::steady_clock;
  const auto no_deadline = Clock::time_point::max();
  auto next_imu_propagation =
      callbacks.on_imu_propagation && use_steady_imu_clock ? Clock::now()
                                                        : no_deadline;
  auto next_output_poll = no_deadline;
  if (callbacks.poll_outputs) {
    {
      const std::lock_guard<std::mutex> lock(events.mutex_);
      if (events.stop_requested_) return;
    }
    callbacks.poll_outputs();
    next_output_poll = Clock::now() + kOutputPollInterval;
  }

  bool needs_sensor_step = false;
  while (true) {
    std::bitset<3> pending_events;
    {
      std::unique_lock<std::mutex> lock(events.mutex_);
      const auto ready = [&] {
        return events.stop_requested_ || events.pending_events_.any() ||
               needs_sensor_step;
      };
      const auto deadline = std::min(next_imu_propagation, next_output_poll);
      if (deadline == no_deadline) {
        events.condition_.wait(lock, ready);
      } else {
        events.condition_.wait_until(lock, deadline, ready);
      }
      if (events.stop_requested_) return;
      pending_events = std::exchange(events.pending_events_, {});
    }

    if (pending_events.test(EventIndex(ProcessingEvent::kBackendReady))) {
      system.RethrowInputFailure();
      system.HandleBackendReady();
    }
    if (needs_sensor_step ||
        pending_events.test(EventIndex(ProcessingEvent::kSensorReady))) {
      needs_sensor_step =
          system.ProcessSensors(callbacks.on_frontend_result)
              .needs_sensor_step;
    }
    if (callbacks.on_imu_propagation) {
      const auto now = Clock::now();
      const bool due =
          use_steady_imu_clock
              ? now >= next_imu_propagation
              : pending_events.test(
                    EventIndex(ProcessingEvent::kImuPropagationDue));
      if (due) {
        if (use_steady_imu_clock) {
          next_imu_propagation = now + kImuPropagationInterval;
        }
        if (const auto propagated = system.PropagateLatest()) {
          callbacks.on_imu_propagation(*propagated);
        }
      }
    }
    if (callbacks.poll_outputs) {
      const auto now = Clock::now();
      if (now >= next_output_poll) {
        next_output_poll = now + kOutputPollInterval;
        callbacks.poll_outputs();
      }
    }
  }
}

}  // namespace livo_atlas::ros_detail
