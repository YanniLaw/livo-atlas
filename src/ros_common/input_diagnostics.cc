#include "livo_atlas/ros_common/input_diagnostics.h"

namespace livo_atlas::ros_detail {

void InputDiagnostics::LogSensorStats(const LivoSystem& system) const {
  constexpr const char* kSensors[] = {"lidar", "imu", "image"};
  const auto counts = system.GetSensorBufferCounts();
  const std::array<std::size_t, 3> buffered = {
      counts.lidar, counts.imu + counts.propagation_imu, counts.image};
  const auto startup = system.GetStartupBufferStats();
  const auto queues = system.GetSensorQueueStats();

  LOG(INFO) << "livo_atlas inputs: lidar="
            << transport_[0].received.load(std::memory_order_relaxed)
            << " imu=" << transport_[1].received.load(std::memory_order_relaxed)
            << " image="
            << transport_[2].received.load(std::memory_order_relaxed);
  LOG(INFO) << "livo_atlas startup: imu_buffered=" << startup.buffered_imu
            << " image_buffered=" << startup.buffered_images
            << " imu_evicted=" << startup.evicted_imu
            << " image_evicted=" << startup.evicted_images
            << " imu_rejected=" << startup.rejected_imu;
  for (std::size_t i = 0; i < queues.size(); ++i) {
    const auto& queue = queues[i];
    LOG(INFO) << "livo_atlas sensor_input sensor=" << kSensors[i]
              << " peak=" << queue.peak
              << " combined_sampled_peak=" << queue.combined_peak
              << " pending=" << queue.pending
              << " system_pending=" << buffered[i] << " transport_lost="
              << transport_[i].lost.load(std::memory_order_relaxed)
              << " conversion_rejected="
              << transport_[i].conversion_rejected.load(
                     std::memory_order_relaxed)
              << " system_rejected=" << queue.system_rejected
              << " overflow_rejected=" << queue.overflow_rejected
              << " closed_rejected=" << queue.closed_rejected;
  }
}

}  // namespace livo_atlas::ros_detail
