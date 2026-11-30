#include "ros_common/processing.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <utility>
#include <variant>

#include "livo_atlas/common/logging.h"
#include "ros_common/input_diagnostics.h"

namespace livo_atlas::ros_detail {
namespace {

using DispatchStatus = SensorDispatcher::DispatchStatus;

constexpr std::size_t kMaxDispatchBatchSize = 32;
constexpr auto kImuPropagationInterval = std::chrono::milliseconds(4);
constexpr auto kOutputPollInterval = std::chrono::milliseconds(1);

std::size_t EventIndex(ProcessingEvent event) {
  return static_cast<std::size_t>(event);
}

}  // namespace

SensorDispatcher::MeasurementCallback MakeMeasurementCallback(
    LivoSystem& system) {
  return [&system](SensorDispatcher::Measurement&& measurement) {
    if (const auto* scan = std::get_if<LidarScan>(&measurement)) {
      return system.AddLidar(*scan);
    }
    if (auto* imu = std::get_if<Imu>(&measurement)) {
      try {
        return system.AddImu(std::move(*imu));
      } catch (const std::invalid_argument& error) {
        LOG(WARNING) << error.what();
        return false;
      }
    }
    return system.AddImage(std::move(std::get<TimedImage>(measurement)));
  };
}

ProcessingStep ProcessSensors(
    SensorDispatcher& dispatcher, LivoSystem& system,
    const LivoSystem::ResultCallback& on_frontend_result) {
  const SensorDispatcher::CapacityCheck would_exceed =
      [&system](const auto& measurement) {
        return std::visit(
            [&system](const auto& sample) {
              return system.WouldExceedInputLimit(sample);
            },
            measurement);
      };
  auto dispatch = DispatchStatus::kEmpty;
  std::size_t dispatched = 0;
  for (; dispatched < kMaxDispatchBatchSize; ++dispatched) {
    dispatch = dispatcher.DispatchOne(would_exceed);
    if (dispatch != DispatchStatus::kDispatched) break;
  }
  if (dispatched != 0) {
    dispatcher.SampleCombinedPeaks(system.GetSensorBufferCounts());
  }

  const auto sync_status = system.Update(on_frontend_result);
  bool dispatched_after_wait = false;
  if (dispatch == DispatchStatus::kDeferred &&
      sync_status == SyncStatus::kWaiting) {
    // Synchronization could not free capacity. Apply the ordinary admission
    // rules to the same head before considering any later input.
    dispatched_after_wait =
        dispatcher.DispatchOne() == DispatchStatus::kDispatched;
    dispatcher.SampleCombinedPeaks(system.GetSensorBufferCounts());
  }
  const bool needs_sensor_step = sync_status != SyncStatus::kWaiting ||
                                 dispatched_after_wait ||
                                 dispatcher.HasPending();
  return {sync_status, needs_sensor_step};
}

void DrainSensors(SensorDispatcher& dispatcher, LivoSystem& system) {
  dispatcher.Close();
  try {
    dispatcher.RethrowFailure();
    const auto report = [](const auto& result, const auto&, double elapsed) {
      LogFrontendUpdate(result.kind, elapsed, /*published=*/false);
    };
    // The fixed tail can synchronize as it is admitted, even with tight
    // sensor-count and timestamp-span limits.
    while (system.Update(report) != SyncStatus::kWaiting ||
           dispatcher.DispatchOne() == DispatchStatus::kDispatched) {
      dispatcher.SampleCombinedPeaks(system.GetSensorBufferCounts());
    }
  } catch (...) {
    system.RecordFailure(std::current_exception());
    throw;
  }
}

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

void RunProcessing(SensorDispatcher& dispatcher, LivoSystem& system,
                   ProcessingEvents& events,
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
      dispatcher.RethrowFailure();
      system.HandleBackendReady();
    }
    if (needs_sensor_step ||
        pending_events.test(EventIndex(ProcessingEvent::kSensorReady))) {
      needs_sensor_step =
          ProcessSensors(dispatcher, system, callbacks.on_frontend_result)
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
