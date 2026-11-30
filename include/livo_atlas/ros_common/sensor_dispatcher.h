#ifndef LIVO_ATLAS_ROS_COMMON_SENSOR_DISPATCHER_H_
#define LIVO_ATLAS_ROS_COMMON_SENSOR_DISPATCHER_H_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <variant>

#include "livo_atlas/sensor/lidar_scan.h"
#include "livo_atlas/sensor/measurements.h"

namespace livo_atlas {

struct SensorBufferCounts;
struct SensorBufferOptions;
struct StartupBufferStats;

namespace ros_detail {

// Enumerator values correspond to SensorDispatcher::Measurement alternatives.
enum class Sensor { kLidar, kImu, kImage };

// Subscription callbacks enqueue owned measurements. One system owner
// dispatches them in enqueue order, including the LiDAR anchors for driver_fix.
class SensorDispatcher {
 public:
  using Measurement = std::variant<LidarScan, Imu, TimedImage>;
  using MeasurementCallback = std::function<bool(Measurement)>;
  using CapacityCheck = std::function<bool(const Measurement&)>;
  enum class DispatchStatus { kEmpty, kDeferred, kDispatched };

  // on_ready must not throw. It runs after enqueueing or storing the first
  // failure, with the queue lock released.
  SensorDispatcher(const SensorBufferOptions& limits, bool stage_timing,
                   MeasurementCallback on_measurement,
                   std::function<void()> on_ready = {});

  void RecordReceived(Sensor sensor);
  void RecordConversionRejection(Sensor sensor);
  void RecordTransportLoss(Sensor sensor, std::uint64_t count);
  bool stage_timing() const { return stage_timing_; }
  bool Add(Measurement measurement);
  void Fail(std::exception_ptr error);
  void RethrowFailure() const;

  // Only the owner dispatches. Both callbacks run outside the queue lock and
  // must not reenter DispatchOne(). A deferred head stays in the queue.
  DispatchStatus DispatchOne(const CapacityCheck& would_exceed = {});
  bool HasPending() const;
  void Close();

  // Called by the system owner.
  void SampleCombinedPeaks(const SensorBufferCounts& counts);
  void LogSensorStats(const SensorBufferCounts& counts,
                      const StartupBufferStats& startup) const;

 private:
  using Clock = std::chrono::steady_clock;

  struct Entry {
    Measurement measurement;
    Clock::time_point enqueue_time;
  };

  struct TransportCounters {
    std::atomic<std::uint64_t> received{0};
    std::atomic<std::uint64_t> conversion_rejected{0};
    std::atomic<std::uint64_t> lost{0};
  };

  struct QueueCounters {
    std::size_t pending = 0;
    std::size_t peak = 0;
    std::size_t combined_peak = 0;
    std::uint64_t overflow_rejected = 0;
    std::uint64_t closed_rejected = 0;
  };

  const bool stage_timing_;
  const MeasurementCallback on_measurement_;
  const std::function<void()> on_ready_;
  const std::array<std::size_t, 3> limits_;
  std::array<TransportCounters, 3> transport_;
  mutable std::mutex mutex_;
  std::array<QueueCounters, 3> counters_;
  std::deque<Entry> queue_;
  bool closed_ = false;
  std::exception_ptr failure_;
  std::array<std::uint64_t, 3> system_rejected_{};
};

}  // namespace ros_detail
}  // namespace livo_atlas

#endif  // LIVO_ATLAS_ROS_COMMON_SENSOR_DISPATCHER_H_
