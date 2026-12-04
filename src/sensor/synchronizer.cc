#include "livo_atlas/sensor/synchronizer.h"

#include <cassert>
#include <cstddef>
#include <optional>
#include <utility>

namespace livo_atlas {
namespace {

bool IsEmpty(const TimedPointCloud& measurement) {
  return !measurement.cloud || measurement.cloud->empty();
}

double ScanEndTime(const TimedPointCloud& scan) {
  return scan.timestamp + PointTimeOffsetMs(scan.cloud->back()) / 1000.0;
}

void TakeImu(double through_time, std::optional<double> after_time,
             SensorBuffers& buffers, SynchronizedUpdate& update) {
  while (!buffers.imu.empty()) {
    const auto& sample = buffers.imu.front();
    if (sample.timestamp > through_time) break;
    if (!after_time || sample.timestamp > *after_time) {
      update.imu.push_back(sample);
    }
    buffers.imu.pop_front();
  }
}

SyncStatus SynchronizeScan(FrontendMode mode, SensorBuffers& buffers,
                           SynchronizedUpdate& update) {
  const bool use_imu = mode == FrontendMode::kLidarInertial;
  const auto& scan = buffers.point_clouds.front();
  if (use_imu && scan.cloud->size() <= 1) {
    buffers.point_clouds.pop_front();
    return SyncStatus::kInvalidCloud;
  }
  if (use_imu && update.reference_time < 0.0) {
    update.reference_time = scan.timestamp;
  }
  update.cloud = scan.cloud;
  update.scan_start_time = scan.timestamp;
  update.timestamp = ScanEndTime(scan);
  if (use_imu) {
    if (buffers.latest_imu_time < update.timestamp) {
      return SyncStatus::kWaiting;
    }
    TakeImu(update.timestamp, std::nullopt, buffers, update);
  }
  buffers.point_clouds.pop_front();
  update.kind = use_imu ? UpdateKind::kLidarInertial : UpdateKind::kLidarOnly;
  return SyncStatus::kReady;
}

void SplitScans(double reference_time, double image_time,
                SensorBuffers& buffers, PointCloud& cloud,
                PointCloud& remainder) {
  // All points retained from the previous cut belong to this update.
  cloud.swap(remainder);
  PointCloud().swap(remainder);
  constexpr std::size_t kPointsPerScanReserve = 24000;
  const std::size_t capacity =
      cloud.size() + kPointsPerScanReserve * buffers.point_clouds.size();
  cloud.reserve(capacity);
  remainder.reserve(capacity);
  while (!buffers.point_clouds.empty()) {
    const auto& scan = buffers.point_clouds.front();
    if (scan.timestamp > image_time) break;
    if (!IsEmpty(scan)) {
      const double scan_start_time = scan.timestamp;
      const float cutoff_ms = (image_time - scan_start_time) * 1000.0f;
      for (auto point : scan.cloud->points) {
        const float offset_ms = PointTimeOffsetMs(point);
        if (offset_ms < cutoff_ms) {
          SetPointTimeOffsetMs(
              point, offset_ms + (scan_start_time - reference_time) * 1000.0f);
          cloud.points.push_back(point);
        } else {
          SetPointTimeOffsetMs(
              point, offset_ms + (scan_start_time - image_time) * 1000.0f);
          remainder.points.push_back(point);
        }
      }
    }
    buffers.point_clouds.pop_front();
  }
}

SyncStatus SynchronizeLivo(double exposure_time, UpdateKind last_update,
                           SensorBuffers& buffers, PointCloud* remainder,
                           PointCloud::Ptr cloud, SynchronizedUpdate& update) {
  const double image_time = buffers.images.front().timestamp + exposure_time;
  if (last_update == UpdateKind::kLidarInertial) {
    update.kind = UpdateKind::kVisual;
    update.timestamp = image_time;
    update.image = std::move(buffers.images.front().bgr);
    buffers.images.pop_front();
    return SyncStatus::kReady;
  }
  if (last_update != UpdateKind::kWaiting &&
      last_update != UpdateKind::kVisual) {
    return SyncStatus::kWaiting;
  }
  if (update.reference_time < 0.0) {
    update.reference_time = buffers.point_clouds.front().timestamp;
  }
  if (image_time < update.reference_time + 0.00001) {
    buffers.images.pop_front();
    return SyncStatus::kImageDropped;
  }
  if (image_time > ScanEndTime(buffers.point_clouds.back()) ||
      image_time > buffers.imu.back().timestamp) {
    return SyncStatus::kWaiting;
  }

  TakeImu(image_time, update.reference_time, buffers, update);
  if (!cloud) cloud.reset(new PointCloud);
  SplitScans(update.reference_time, image_time, buffers, *cloud, *remainder);
  update.cloud = std::move(cloud);
  update.timestamp = image_time;
  update.kind = UpdateKind::kLidarInertial;
  return SyncStatus::kReady;
}

SyncStatus Synchronize(FrontendMode mode, double exposure_time,
                       UpdateKind last_update, SensorBuffers& buffers,
                       PointCloud* remainder, const PointCloud::Ptr& cloud,
                       SynchronizedUpdate& update) {
  if (buffers.point_clouds.empty()) return SyncStatus::kWaiting;
  if (IsEmpty(buffers.point_clouds.front())) {
    buffers.point_clouds.pop_front();
    return SyncStatus::kInvalidCloud;
  }
  if (IsEmpty(buffers.point_clouds.back())) {
    buffers.point_clouds.pop_back();
    return SyncStatus::kInvalidCloud;
  }
  if (mode != FrontendMode::kLidarOnly && buffers.imu.empty()) {
    return SyncStatus::kWaiting;
  }
  switch (mode) {
    case FrontendMode::kLidarOnly:
    case FrontendMode::kLidarInertial:
      return SynchronizeScan(mode, buffers, update);
    case FrontendMode::kLidarInertialVisual:
      // A pending VIO still crosses the three-queue readiness check.
      if (buffers.images.empty()) return SyncStatus::kWaiting;
      return SynchronizeLivo(exposure_time, last_update, buffers, remainder,
                             cloud, update);
  }
  return SyncStatus::kWaiting;
}

}  // namespace

SensorSynchronizer::SensorSynchronizer(FrontendMode mode, double exposure_time)
    : mode_(mode), exposure_time_(exposure_time) {}

SyncStatus SensorSynchronizer::TrySynchronize(SensorBuffers* buffers,
                                             double estimate_time,
                                             SynchronizedUpdate* update) {
  assert(buffers != nullptr);
  assert(update != nullptr);
  SynchronizedUpdate next;
  const bool use_first_lidar_time =
      last_update_ == UpdateKind::kWaiting && estimate_time < 0.0;
  next.reference_time = use_first_lidar_time ? first_lidar_time_ : estimate_time;
  const auto status = Synchronize(mode_, exposure_time_, last_update_, *buffers,
                                  &remaining_cloud_, {}, next);
  if (use_first_lidar_time) first_lidar_time_ = next.reference_time;
  if (status == SyncStatus::kReady) {
    last_update_ = next.kind;
    *update = std::move(next);
  }
  return status;
}

SyncStatus SensorSynchronizer::TrySynchronize(
    SensorBuffers* buffers, SynchronizedMeasurements* measurements) const {
  assert(buffers != nullptr);
  assert(measurements != nullptr);
  const auto scan = buffers->point_clouds.empty()
                        ? PointCloud::Ptr{}
                        : buffers->point_clouds.front().cloud;
  SynchronizedUpdate next;
  next.reference_time = measurements->last_lidar_update_time;
  const auto status =
      Synchronize(mode_, exposure_time_, measurements->update_kind, *buffers,
                  measurements->next_cloud.get(), measurements->current_cloud,
                  next);
  measurements->last_lidar_update_time = next.reference_time;
  if (mode_ != FrontendMode::kLidarInertialVisual && next.cloud) {
    measurements->scan_start_time = next.scan_start_time;
    measurements->scan_end_time = next.timestamp;
    measurements->lidar_cloud = scan;
    if (mode_ == FrontendMode::kLidarInertial) {
      measurements->current_cloud = scan;
    }
  }
  if (status != SyncStatus::kReady) return status;

  measurements->update_kind = next.kind;
  if (next.kind == UpdateKind::kVisual) measurements->updates.clear();
  auto& group = measurements->updates.emplace_back();
  if (next.kind == UpdateKind::kVisual) {
    group.lidar_update_time = next.reference_time;
    group.visual_update_time = next.timestamp;
    group.image = std::move(next.image);
  } else {
    group.lidar_update_time = next.timestamp;
    group.imu.assign(next.imu.begin(), next.imu.end());
  }
  return status;
}

}  // namespace livo_atlas
