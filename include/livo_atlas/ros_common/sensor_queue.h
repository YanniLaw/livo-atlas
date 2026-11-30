#ifndef LIVO_ATLAS_ROS_COMMON_SENSOR_QUEUE_H_
#define LIVO_ATLAS_ROS_COMMON_SENSOR_QUEUE_H_

#include <array>
#include <atomic>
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

struct SensorBufferCounts;
struct SensorBufferOptions;
struct StartupBufferStats;

namespace ros_detail {

// Enumerator values correspond to SensorQueue::Measurement alternatives.
enum class Sensor { kLidar, kImu, kImage };

// Subscription callbacks produce owned measurements. One system owner
// consumes them in enqueue order, including the LiDAR anchors for driver_fix.
class SensorQueue {
 public:
  using Measurement = std::variant<LidarScan, Imu, TimedImage>;

  // on_ready must not throw. It runs after enqueueing or storing the first
  // failure, with the queue lock released.
  SensorQueue(const SensorBufferOptions& limits, bool stage_timing,
              std::function<void()> on_ready = {});

  void RecordReceived(Sensor sensor);
  void RecordConversionRejection(Sensor sensor);
  void RecordTransportLoss(Sensor sensor, std::uint64_t count);
  bool stage_timing() const { return stage_timing_; }
  bool Push(Measurement measurement);
  void Fail(std::exception_ptr error);
  void RethrowFailure() const;

  // Only the consumer may inspect and remove the front. The view remains
  // valid until that consumer pops it, including while producers append.
  const Measurement* Front() const;
  std::optional<Measurement> TryPop();
  void Close();

  // Called by the system owner.
  void RecordSystemAdmission(Sensor sensor, bool accepted);
  void SampleCombinedPeaks(const SensorBufferCounts& counts);
  void LogSensorStats(const SensorBufferCounts& counts,
                      const StartupBufferStats& startup) const;

 private:
  using Clock = std::chrono::steady_clock;

  struct Entry {
    Measurement measurement;
    Clock::time_point enqueued;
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
    std::uint64_t overflow = 0;
    std::uint64_t closed = 0;
  };

  const bool stage_timing_;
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

#endif  // LIVO_ATLAS_ROS_COMMON_SENSOR_QUEUE_H_
