#include "livo_atlas/ros_common/sensor_dispatcher.h"

#include <algorithm>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "common/timing.h"
#include "livo_atlas/core/livo_system.h"
#include "ros_common/input_diagnostics.h"

namespace livo_atlas::ros_detail {
namespace {

constexpr const char* kSensors[] = {"lidar", "imu", "image"};
constexpr const char* kEnqueueStages[] = {
    "lidar_enqueue_wait", "imu_enqueue_wait", "image_enqueue_wait"};
constexpr const char* kResidenceStages[] = {
    "lidar_queue_residence", "imu_queue_residence", "image_queue_residence"};

std::size_t Index(Sensor sensor) { return static_cast<std::size_t>(sensor); }

std::array<std::size_t, 3> Buffered(const SensorBufferCounts& counts) {
  return {counts.lidar, counts.imu + counts.propagation_imu, counts.image};
}

}  // namespace

SensorDispatcher::SensorDispatcher(
    const SensorBufferOptions& limits, bool stage_timing,
    MeasurementCallback on_measurement, std::function<void()> on_ready)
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

void SensorDispatcher::RecordReceived(Sensor sensor) {
  transport_[Index(sensor)].received.fetch_add(1, std::memory_order_relaxed);
}

void SensorDispatcher::RecordConversionRejection(Sensor sensor) {
  transport_[Index(sensor)].conversion_rejected.fetch_add(
      1, std::memory_order_relaxed);
}

void SensorDispatcher::RecordTransportLoss(Sensor sensor, std::uint64_t count) {
  transport_[Index(sensor)].lost.fetch_add(count, std::memory_order_relaxed);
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
  if (accepted && stage_timing_) {
    LogStageTiming(kEnqueueStages[sensor_index], enqueue_time - start);
  }
  if (on_ready_) on_ready_();
  return accepted;
}

void SensorDispatcher::Fail(std::exception_ptr error) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (failure_) return;
    failure_ = error;
    closed_ = true;
  }
  if (error && on_ready_) on_ready_();
}

void SensorDispatcher::RethrowFailure() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
}

bool SensorDispatcher::HasPending() const {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (failure_) std::rethrow_exception(failure_);
  return !queue_.empty();
}

SensorDispatcher::DispatchStatus SensorDispatcher::DispatchOne(
    const CapacityCheck& would_exceed) {
  bool deferred = false;
  if (would_exceed) {
    const Measurement* head;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (failure_) std::rethrow_exception(failure_);
      if (queue_.empty()) return DispatchStatus::kEmpty;
      head = &queue_.front().measurement;
    }
    // Producers only append. The sole consumer keeps the head alive.
    deferred = would_exceed(*head);
  }

  std::optional<Entry> entry;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (failure_) std::rethrow_exception(failure_);
    if (deferred) return DispatchStatus::kDeferred;
    if (queue_.empty()) return DispatchStatus::kEmpty;
    entry.emplace(std::move(queue_.front()));
    --counters_[entry->measurement.index()].pending;
    queue_.pop_front();
  }
  const auto sensor_index = entry->measurement.index();
  LogStageTiming(kResidenceStages[sensor_index], entry->enqueue_time);
  if (!on_measurement_(std::move(entry->measurement))) {
    ++system_rejected_[sensor_index];
  }
  return DispatchStatus::kDispatched;
}

void SensorDispatcher::Close() {
  const std::lock_guard<std::mutex> lock(mutex_);
  closed_ = true;
}

void SensorDispatcher::SampleCombinedPeaks(const SensorBufferCounts& counts) {
  const auto buffered = Buffered(counts);
  const std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t i = 0; i < counters_.size(); ++i) {
    auto& counters = counters_[i];
    counters.combined_peak =
        std::max(counters.combined_peak, buffered[i] + counters.pending);
  }
}

void SensorDispatcher::LogSensorStats(const SensorBufferCounts& counts,
                                      const StartupBufferStats& startup) const {
  const auto buffered = Buffered(counts);
  std::array<QueueCounters, 3> counters;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    counters = counters_;
  }
  LogInputDiagnostics(transport_[0].received.load(std::memory_order_relaxed),
                      transport_[1].received.load(std::memory_order_relaxed),
                      transport_[2].received.load(std::memory_order_relaxed),
                      startup);
  for (std::size_t i = 0; i < counters.size(); ++i) {
    const auto& queue = counters[i];
    LOG(INFO) << "livo_atlas sensor_input sensor=" << kSensors[i]
              << " peak=" << queue.peak
              << " combined_sampled_peak=" << queue.combined_peak
              << " pending=" << queue.pending
              << " system_pending=" << buffered[i] << " transport_lost="
              << transport_[i].lost.load(std::memory_order_relaxed)
              << " conversion_rejected="
              << transport_[i].conversion_rejected.load(
                     std::memory_order_relaxed)
              << " system_rejected=" << system_rejected_[i]
              << " overflow_rejected=" << queue.overflow_rejected
              << " closed_rejected=" << queue.closed_rejected;
  }
}

}  // namespace livo_atlas::ros_detail
