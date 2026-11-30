#include "ros_common/processing.h"

#include <cstddef>
#include <exception>
#include <stdexcept>
#include <utility>
#include <variant>

#include "livo_atlas/common/logging.h"
#include "ros_common/input_diagnostics.h"

namespace livo_atlas::ros_detail {
namespace {

constexpr std::size_t kBatchSize = 32;

bool AddToSystem(SensorQueue::Measurement& measurement, LivoSystem& system) {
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
}

bool TransferFront(SensorQueue& input, LivoSystem& system) {
  auto measurement = input.TryPop();
  if (!measurement) return false;
  const auto sensor = static_cast<Sensor>(measurement->index());
  input.RecordSystemAdmission(sensor, AddToSystem(*measurement, system));
  return true;
}

}  // namespace

ProcessingStep ProcessSensors(SensorQueue& input, LivoSystem& system,
                              const LivoSystem::ResultCallback& result) {
  bool at_limit = false;
  std::size_t transferred = 0;
  for (; transferred < kBatchSize; ++transferred) {
    const auto* measurement = input.Front();
    if (!measurement) break;
    at_limit = std::visit(
        [&system](const auto& sample) {
          return system.WouldExceedInputLimit(sample);
        },
        *measurement);
    if (at_limit) break;
    TransferFront(input, system);
  }
  if (transferred != 0) {
    input.SampleCombinedPeaks(system.GetSensorBufferCounts());
  }

  const auto status = system.Update(result);
  bool transferred_after_wait = false;
  if (at_limit && status == SyncStatus::kWaiting) {
    // Synchronization could not free capacity. Apply the ordinary admission
    // rules to the same head before considering any later input.
    transferred_after_wait = TransferFront(input, system);
    input.SampleCombinedPeaks(system.GetSensorBufferCounts());
  }
  return {status, status != SyncStatus::kWaiting || transferred_after_wait ||
                      input.Front() != nullptr};
}

void DrainSensors(SensorQueue& input, LivoSystem& system) {
  input.Close();
  try {
    input.RethrowFailure();
    const auto report = [](const auto& result, const auto&, double elapsed) {
      LogFrontendUpdate(result.kind, elapsed, /*published=*/false);
    };
    // The fixed tail can synchronize as it is admitted, even with tight
    // sensor-count and timestamp-span limits.
    while (system.Update(report) != SyncStatus::kWaiting ||
           TransferFront(input, system)) {
      input.SampleCombinedPeaks(system.GetSensorBufferCounts());
    }
  } catch (...) {
    system.RecordFailure(std::current_exception());
    throw;
  }
}

}  // namespace livo_atlas::ros_detail
