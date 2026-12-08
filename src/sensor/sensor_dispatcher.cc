#include "livo_atlas/sensor/sensor_dispatcher.h"

#include <algorithm>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "livo_atlas/common/timing.h"
#include "livo_atlas/core/system_options.h"

namespace livo_atlas {
namespace {

constexpr const char* kSensors[] = {"lidar", "imu", "image"};
constexpr const char* kEnqueueStages[] = {
    "lidar_enqueue_wait", "imu_enqueue_wait", "image_enqueue_wait"};
constexpr const char* kResidenceStages[] = {
    "lidar_queue_residence", "imu_queue_residence", "image_queue_residence"};
constexpr const char* kAdmissionStages[] = {
    "lidar_admission", "imu_admission", "image_admission"};

}  // namespace

SensorDispatcher::SensorDispatcher(
    const SensorBufferOptions& limits, bool stage_timing,
    MeasurementCallback on_measurement, ReadyCallback on_ready)
    : stage_timing_(stage_timing),
      on_measurement_(std::move(on_measurement)),
      on_ready_(std::move(on_ready)),
      limits_{static_cast<std::size_t>(limits.max_lidar_scans),
              static_cast<std::size_t>(limits.max_imu_samples),
              static_cast<std::size_t>(limits.max_images)} {
  if (!on_measurement_) {
    throw std::invalid_argument(
        "SensorDispatcher requires a measurement callback");
  }
}

bool SensorDispatcher::Add(Measurement measurement) {
  const auto sensor_index = measurement.index();
  const auto start = StartTiming(stage_timing_);
  Clock::time_point enqueue_time;
  bool accepted = false;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    auto& counters = counters_[sensor_index];
    if (closed_) {
      ++counters.closed_rejected;
      return false;
    }
    if (counters.pending == limits_[sensor_index]) {
      std::ostringstream message;
      message << "ROS sensor input overflow: " << kSensors[sensor_index]
              << " count=" << counters.pending
              << " limit=" << limits_[sensor_index]
              << " timestamp=" << std::setprecision(17)
              << std::visit([](const auto& m) { return m.timestamp; },
                            measurement);
      failure_ = std::make_exception_ptr(std::overflow_error(message.str()));
      closed_ = true;
      ++counters.overflow_rejected;
    } else {
      enqueue_time = StartTiming(stage_timing_);
      queue_.push_back({std::move(measurement), enqueue_time});
      ++counters.pending;
      counters.peak = std::max(counters.peak, counters.pending);
      accepted = true;
    }
  }
  // Wake the consumer before recording diagnostics on the producer.
  if (on_ready_) on_ready_();
  if (accepted && stage_timing_) {
    LogStageTiming(kEnqueueStages[sensor_index], enqueue_time - start,
                   enqueue_time);
  }
  return accepted;
}

void SensorDispatcher::Fail(std::exception_ptr error) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) return;
    failure_ = error;
    closed_ = true;
  }
  if (error && on_ready_) on_ready_();
}

void SensorDispatcher::RethrowFailure() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
}

bool SensorDispatcher::failed() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return static_cast<bool>(failure_);
}

bool SensorDispatcher::HasPending() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
  return !queue_.empty();
}

SensorDispatcher::DispatchStatus SensorDispatcher::DispatchOne(
    const CapacityCheck& would_exceed) {
  return Dispatch(std::nullopt, would_exceed);
}

SensorDispatcher::DispatchStatus SensorDispatcher::DispatchOne(
    Sensor sensor, const CapacityCheck& would_exceed) {
  return Dispatch(sensor, would_exceed);
}

SensorDispatcher::DispatchStatus SensorDispatcher::Dispatch(
    std::optional<Sensor> sensor, const CapacityCheck& would_exceed) {
  std::unique_lock<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
  if (queue_.empty()) return DispatchStatus::kEmpty;

  std::deque<Entry>::difference_type offset = 0;
  if (sensor) {
    const auto sensor_index = static_cast<std::size_t>(*sensor);
    const auto selected = std::find_if(
        queue_.begin(), queue_.end(), [sensor_index](const Entry& entry) {
          return entry.measurement.index() == sensor_index;
        });
    if (selected == queue_.end()) return DispatchStatus::kEmpty;
    offset = selected - queue_.begin();
  }

  if (would_exceed) {
    const Measurement& measurement = queue_[offset].measurement;
    // Appending preserves references and positions. Only the owner removes.
    lock.unlock();
    const bool deferred = would_exceed(measurement);
    lock.lock();
    if (failure_) std::rethrow_exception(failure_);
    if (deferred) return DispatchStatus::kDeferred;
  }

  Entry entry = std::move(queue_[offset]);
  const auto sensor_index = entry.measurement.index();
  --counters_[sensor_index].pending;
  if (offset == 0) {
    queue_.pop_front();
  } else {
    queue_.erase(queue_.begin() + offset);
  }
  lock.unlock();

  LogStageTiming(kResidenceStages[sensor_index], entry.enqueue_time);
  const auto admission_start = StartTiming(stage_timing_);
  const bool accepted = on_measurement_(std::move(entry.measurement));
  const auto admission_end = StartTiming(stage_timing_);
  if (stage_timing_) {
    LogStageTiming(kAdmissionStages[sensor_index],
                   admission_end - admission_start, admission_end);
  }
  if (!accepted) {
    lock.lock();
    ++counters_[sensor_index].system_rejected;
  }
  return DispatchStatus::kDispatched;
}

bool SensorDispatcher::Close() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return !std::exchange(closed_, true);
}

void SensorDispatcher::SampleCombinedPeaks(
    const std::array<std::size_t, 3>& buffered) {
  const std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < counters_.size(); ++i) {
    auto& counters = counters_[i];
    counters.sampled_combined_peak = std::max(counters.sampled_combined_peak,
                                              buffered[i] + counters.pending);
  }
}

SensorDispatcher::QueueStats SensorDispatcher::GetStats() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  return counters_;
}

}  // namespace livo_atlas
