#ifndef LIVO_ATLAS_SENSOR_SENSOR_DISPATCHER_H_
#define LIVO_ATLAS_SENSOR_SENSOR_DISPATCHER_H_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <variant>

#include "livo_atlas/sensor/lidar_scan.h"
#include "livo_atlas/sensor/measurements.h"

namespace livo_atlas {

struct SensorBufferOptions;

// Enumerator values correspond to SensorDispatcher::Measurement alternatives.
enum class Sensor { kLidar, kImu, kImage };

// Producers enqueue owned measurements. One system owner dispatches them.
class SensorDispatcher {
 public:
  using Measurement = std::variant<LidarScan, Imu, TimedImage>;
  using MeasurementCallback = std::function<bool(Measurement)>;
  using CapacityCheck = std::function<bool(const Measurement&)>;
  using ReadyCallback = std::function<void()>;
  enum class DispatchStatus { kEmpty, kDeferred, kDispatched };

  struct SensorQueueStats {
    std::size_t pending = 0;
    std::size_t peak = 0;
    std::size_t sampled_combined_peak = 0;
    std::uint64_t overflow_rejected = 0;
    std::uint64_t closed_rejected = 0;
    std::uint64_t system_rejected = 0;
  };
  using QueueStats = std::array<SensorQueueStats, 3>;

  // on_ready must not throw. It runs after enqueueing or storing the first
  // failure, with the queue lock released.
  SensorDispatcher(const SensorBufferOptions& limits, bool stage_timing,
                   MeasurementCallback on_measurement,
                   ReadyCallback on_ready = {});

  bool Add(Measurement measurement);
  void Fail(std::exception_ptr error);
  void RethrowFailure() const;
  bool failed() const;

  // Only the owner dispatches. Both callbacks run outside the queue lock and
  // must not reenter DispatchOne(). A deferred head stays in the queue.
  DispatchStatus DispatchOne(const CapacityCheck& would_exceed = {});

  // Checks the earliest queued measurement from this sensor, leaving every
  // other measurement in place.
  DispatchStatus DispatchOne(Sensor sensor, const CapacityCheck& would_exceed);

  bool HasPending() const;
  bool Close();

  // Called by the system owner with the LiDAR, IMU and image buffer sizes.
  void SampleCombinedPeaks(const std::array<std::size_t, 3>& buffered);
  QueueStats GetStats() const;

 private:
  using Clock = std::chrono::steady_clock;

  struct Entry {
    Measurement measurement;
    Clock::time_point enqueue_time;
  };

  DispatchStatus Dispatch(std::optional<Sensor> sensor,
                          const CapacityCheck& would_exceed);

  const bool stage_timing_;
  const MeasurementCallback on_measurement_;
  const ReadyCallback on_ready_;
  const std::array<std::size_t, 3> limits_;
  mutable std::mutex mutex_;
  QueueStats counters_;
  std::deque<Entry> queue_;
  bool closed_ = false;
  std::exception_ptr failure_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_SENSOR_SENSOR_DISPATCHER_H_
