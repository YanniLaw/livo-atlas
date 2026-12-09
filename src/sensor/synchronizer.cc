#include "livo_atlas/sensor/synchronizer.h"

#include <cassert>
#include <cstddef>
#include <optional>
#include <utility>

namespace livo_atlas {
namespace {

struct SyncResult {
  SyncStatus status;
  SyncWaitReason wait_reason = SyncWaitReason::kNone;
};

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

SyncResult SynchronizeScan(FrontendMode mode, SensorBuffers& buffers,
                           SynchronizedUpdate& update) {
  const bool use_imu = mode == FrontendMode::kLidarInertial;
  const auto& scan = buffers.point_clouds.front();
  if (use_imu && scan.cloud->size() <= 1) {
    buffers.point_clouds.pop_front();
    return {SyncStatus::kInvalidCloud};
  }
  update.cloud = scan.cloud;
  if (use_imu) update.reference_time = scan.timestamp;
  update.scan_start_time = scan.timestamp;
  update.timestamp = ScanEndTime(scan);
  if (use_imu) {
    if (buffers.latest_imu_time < update.timestamp) {
      return {SyncStatus::kWaiting, SyncWaitReason::kImuCoverage};
    }
    TakeImu(update.timestamp, std::nullopt, buffers, update);
  }
  buffers.point_clouds.pop_front();
  update.kind = use_imu ? UpdateKind::kLidarInertial : UpdateKind::kLidarOnly;
  return {SyncStatus::kReady};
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

SyncResult SynchronizeLivo(double exposure_time, UpdateKind last_update,
                           SensorBuffers& buffers, PointCloud& remainder,
                           SynchronizedUpdate& update) {
  const double image_time = buffers.images.front().timestamp + exposure_time;
  if (last_update == UpdateKind::kLidarInertial) {
    update.kind = UpdateKind::kVisual;
    update.timestamp = image_time;
    update.image = std::move(buffers.images.front().bgr);
    buffers.images.pop_front();
    return {SyncStatus::kReady};
  }
  if (last_update != UpdateKind::kWaiting &&
      last_update != UpdateKind::kVisual) {
    return {SyncStatus::kWaiting};
  }
  if (image_time < update.reference_time + 0.00001) {
    buffers.images.pop_front();
    return {SyncStatus::kImageDropped};
  }
  if (image_time > ScanEndTime(buffers.point_clouds.back())) {
    return {SyncStatus::kWaiting, SyncWaitReason::kLidarCoverage};
  }
  if (image_time > buffers.imu.back().timestamp) {
    return {SyncStatus::kWaiting, SyncWaitReason::kImuCoverage};
  }

  TakeImu(image_time, update.reference_time, buffers, update);
  PointCloud::Ptr cloud(new PointCloud);
  SplitScans(update.reference_time, image_time, buffers, *cloud, remainder);
  update.cloud = std::move(cloud);
  update.timestamp = image_time;
  update.kind = UpdateKind::kLidarInertial;
  return {SyncStatus::kReady};
}

SyncResult Synchronize(FrontendMode mode, double exposure_time,
                       UpdateKind last_update, SensorBuffers& buffers,
                       PointCloud& remainder, SynchronizedUpdate& update) {
  if (mode == FrontendMode::kLidarInertialVisual &&
      last_update == UpdateKind::kLidarInertial) {
    if (buffers.images.empty())
      return {SyncStatus::kWaiting, SyncWaitReason::kImage};
    return SynchronizeLivo(exposure_time, last_update, buffers, remainder,
                           update);
  }
  if (buffers.point_clouds.empty())
    return {SyncStatus::kWaiting, SyncWaitReason::kLidar};
  if (IsEmpty(buffers.point_clouds.front())) {
    buffers.point_clouds.pop_front();
    return {SyncStatus::kInvalidCloud};
  }
  if (IsEmpty(buffers.point_clouds.back())) {
    buffers.point_clouds.pop_back();
    return {SyncStatus::kInvalidCloud};
  }
  if (mode != FrontendMode::kLidarInertialVisual &&
      last_update != UpdateKind::kWaiting &&
      ScanEndTime(buffers.point_clouds.front()) <= update.reference_time) {
    buffers.point_clouds.pop_front();
    return {SyncStatus::kStaleCloud};
  }
  if (mode != FrontendMode::kLidarOnly && buffers.imu.empty()) {
    return {SyncStatus::kWaiting, SyncWaitReason::kImu};
  }
  switch (mode) {
    case FrontendMode::kLidarOnly:
    case FrontendMode::kLidarInertial:
      return SynchronizeScan(mode, buffers, update);
    case FrontendMode::kLidarInertialVisual:
      if (buffers.images.empty())
        return {SyncStatus::kWaiting, SyncWaitReason::kImage};
      return SynchronizeLivo(exposure_time, last_update, buffers, remainder,
                             update);
  }
  return {SyncStatus::kWaiting};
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
  if (!first_lidar_time_ && !buffers->point_clouds.empty() &&
      !IsEmpty(buffers->point_clouds.front()) &&
      (mode_ != FrontendMode::kLidarInertial ||
       buffers->point_clouds.front().cloud->size() > 1)) {
    first_lidar_time_ = buffers->point_clouds.front().timestamp;
  }
  next.reference_time =
      last_update_ == UpdateKind::kWaiting && estimate_time < 0
          ? first_lidar_time_.value_or(estimate_time)
          : estimate_time;
  const auto result = Synchronize(mode_, exposure_time_, last_update_, *buffers,
                                  remaining_cloud_, next);
  wait_reason_ = result.wait_reason;
  if (result.status == SyncStatus::kReady) {
    last_update_ = next.kind;
    *update = std::move(next);
  }
  return result.status;
}

}  // namespace livo_atlas
