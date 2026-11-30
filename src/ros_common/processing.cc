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

constexpr std::size_t kBatchSize = 32;
constexpr auto kImuInterval = std::chrono::milliseconds(4);
constexpr auto kOutputInterval = std::chrono::milliseconds(1);

std::size_t Index(ProcessingEvent event) {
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

ProcessingStep ProcessSensors(SensorDispatcher& dispatcher, LivoSystem& system,
                              const LivoSystem::ResultCallback& on_result) {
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
  for (; dispatched < kBatchSize; ++dispatched) {
    dispatch = dispatcher.DispatchOne(would_exceed);
    if (dispatch != DispatchStatus::kDispatched) break;
  }
  if (dispatched != 0) {
    dispatcher.SampleCombinedPeaks(system.GetSensorBufferCounts());
  }

  const auto status = system.Update(on_result);
  bool dispatched_after_wait = false;
  if (dispatch == DispatchStatus::kDeferred && status == SyncStatus::kWaiting) {
    // Synchronization could not free capacity. Apply the ordinary admission
    // rules to the same head before considering any later input.
    dispatched_after_wait =
        dispatcher.DispatchOne() == DispatchStatus::kDispatched;
    dispatcher.SampleCombinedPeaks(system.GetSensorBufferCounts());
  }
  const bool more_work = status != SyncStatus::kWaiting ||
                         dispatched_after_wait || dispatcher.HasPending();
  return {status, more_work};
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
    pending_.set(Index(event));
  }
  condition_.notify_one();
}

void ProcessingEvents::Stop() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  condition_.notify_one();
}

void RunProcessing(SensorDispatcher& dispatcher, LivoSystem& system,
                   ProcessingEvents& events,
                   const ProcessingCallbacks& callbacks,
                   bool use_steady_imu_clock) {
  using Clock = std::chrono::steady_clock;
  const auto no_deadline = Clock::time_point::max();
  auto next_imu = callbacks.publish_imu && use_steady_imu_clock
                      ? Clock::now()
                      : no_deadline;
  auto next_output = no_deadline;
  if (callbacks.poll_outputs) {
    {
      const std::lock_guard<std::mutex> lock(events.mutex_);
      if (events.stop_) return;
    }
    callbacks.poll_outputs();
    next_output = Clock::now() + kOutputInterval;
  }

  bool more_work = false;
  while (true) {
    std::bitset<3> pending;
    {
      std::unique_lock<std::mutex> lock(events.mutex_);
      const auto ready = [&] {
        return events.stop_ || events.pending_.any() || more_work;
      };
      const auto deadline = std::min(next_imu, next_output);
      if (deadline == no_deadline) {
        events.condition_.wait(lock, ready);
      } else {
        events.condition_.wait_until(lock, deadline, ready);
      }
      if (events.stop_) return;
      pending = std::exchange(events.pending_, {});
    }

    if (pending.test(Index(ProcessingEvent::kBackend))) {
      dispatcher.RethrowFailure();
      system.HandleBackendReady();
    }
    if (more_work || pending.test(Index(ProcessingEvent::kSensor))) {
      more_work =
          ProcessSensors(dispatcher, system, callbacks.result).more_work;
    }
    if (callbacks.publish_imu) {
      const auto now = Clock::now();
      const bool due = use_steady_imu_clock
                           ? now >= next_imu
                           : pending.test(Index(ProcessingEvent::kImu));
      if (due) {
        if (use_steady_imu_clock) next_imu = now + kImuInterval;
        if (const auto propagated = system.PropagateLatest()) {
          callbacks.publish_imu(*propagated);
        }
      }
    }
    if (callbacks.poll_outputs) {
      const auto now = Clock::now();
      if (now >= next_output) {
        next_output = now + kOutputInterval;
        callbacks.poll_outputs();
      }
    }
  }
}

}  // namespace livo_atlas::ros_detail
