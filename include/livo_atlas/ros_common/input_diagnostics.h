#ifndef LIVO_ATLAS_ROS_COMMON_INPUT_DIAGNOSTICS_H_
#define LIVO_ATLAS_ROS_COMMON_INPUT_DIAGNOSTICS_H_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/sensor/sensor_dispatcher.h"

namespace livo_atlas::ros_detail {

class InputDiagnostics {
 public:
  explicit InputDiagnostics(bool stage_timing) : stage_timing_(stage_timing) {}

  bool stage_timing() const { return stage_timing_; }

  void RecordReceived(Sensor sensor) {
    transport_[static_cast<std::size_t>(sensor)].received.fetch_add(
        1, std::memory_order_relaxed);
  }

  void RecordConversionRejection(Sensor sensor) {
    transport_[static_cast<std::size_t>(sensor)].conversion_rejected.fetch_add(
        1, std::memory_order_relaxed);
  }

  void RecordTransportLoss(Sensor sensor, std::uint64_t count) {
    transport_[static_cast<std::size_t>(sensor)]
        .observed_message_losses.fetch_add(count, std::memory_order_relaxed);
  }

  void LogSensorStats(const LivoSystem& system) const;

 private:
  struct TransportCounters {
    std::atomic<std::uint64_t> received{0};
    std::atomic<std::uint64_t> conversion_rejected{0};
    std::atomic<std::uint64_t> observed_message_losses{0};
  };

  const bool stage_timing_;
  std::array<TransportCounters, 3> transport_;
};

template <typename Sample, typename Converter>
void ConvertAndEnqueue(LivoSystem& system, InputDiagnostics& diagnostics,
                       Sensor sensor, Converter convert) {
  constexpr const char* kStages[] = {"lidar_conversion", "imu_conversion",
                                     "image_conversion"};
  diagnostics.RecordReceived(sensor);
  const auto start = StartTiming(diagnostics.stage_timing());
  Sample sample;
  std::string error;
  try {
    error = convert(&sample);
  } catch (const std::invalid_argument& invalid) {
    error = invalid.what();
  }
  const auto conversion_end = StartTiming(diagnostics.stage_timing());
  if (!error.empty()) {
    diagnostics.RecordConversionRejection(sensor);
    LOG(WARNING) << error;
  } else {
    system.Enqueue(std::move(sample));
  }
  if (diagnostics.stage_timing()) {
    LogStageTiming(kStages[static_cast<std::size_t>(sensor)],
                   conversion_end - start);
  }
}

inline void LogPropagationInterval(SteadyClock::time_point* previous) {
  const auto now = SteadyClock::now();
  if (*previous != SteadyClock::time_point{}) {
    LogStageTiming("imu_propagation_interval", now - *previous);
  }
  *previous = now;
}

inline void LogFrontendUpdate(UpdateKind kind, double frontend_seconds,
                              bool published) {
  LOG(INFO) << "livo_atlas update kind="
            << (kind == UpdateKind::kVisual ? "vio" : "lio")
            << " frontend_process_seconds=" << std::fixed
            << std::setprecision(9) << frontend_seconds
            << " ros_published=" << (published ? 1 : 0);
}

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_INPUT_DIAGNOSTICS_H_
