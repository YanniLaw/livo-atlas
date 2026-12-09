#include "livo_atlas/sensor/synchronizer.h"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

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
                PointCloud& remainder, std::vector<double>& remaining_times,
                std::optional<double>& remainder_time) {
  struct TimedPoint {
    double timestamp;
    Point point;
  };
  std::vector<TimedPoint> points;
  if (remainder_time) {
    points.reserve(remainder.size());
    for (std::size_t i = 0; i < remainder.size(); ++i) {
      points.push_back({remaining_times[i], remainder[i]});
    }
  }
  while (!buffers.point_clouds.empty()) {
    const auto& scan = buffers.point_clouds.front();
    if (scan.timestamp > image_time) break;
    if (!IsEmpty(scan)) {
      for (const auto& point : *scan.cloud) {
        points.push_back(
            {scan.timestamp + PointTimeOffsetMs(point) / 1000.0, point});
      }
    }
    buffers.point_clouds.pop_front();
  }
  const auto earlier = [](const TimedPoint& first, const TimedPoint& second) {
    return first.timestamp < second.timestamp;
  };
  if (!std::is_sorted(points.begin(), points.end(), earlier)) {
    std::stable_sort(points.begin(), points.end(), earlier);
  }
  cloud.clear();
  remainder.clear();
  remaining_times.clear();
  cloud.reserve(points.size());
  for (auto& sample : points) {
    const bool before_cut = sample.timestamp < image_time;
    const double origin = before_cut ? reference_time : image_time;
    SetPointTimeOffsetMs(sample.point, (sample.timestamp - origin) * 1000);
    (before_cut ? cloud : remainder).push_back(sample.point);
    if (!before_cut) remaining_times.push_back(sample.timestamp);
  }
  remainder_time = image_time;
}

SyncResult SynchronizeLivo(double exposure_time, UpdateKind last_update,
                           SensorBuffers& buffers, PointCloud& remainder,
                           std::optional<double>& remainder_time,
                           std::vector<double>& remaining_times,
                           std::optional<double> lidar_coverage_time,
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
  if (!lidar_coverage_time || image_time > *lidar_coverage_time) {
    return {SyncStatus::kWaiting, SyncWaitReason::kLidarCoverage};
  }
  if (image_time > buffers.imu.back().timestamp) {
    return {SyncStatus::kWaiting, SyncWaitReason::kImuCoverage};
  }

  TakeImu(image_time, update.reference_time, buffers, update);
  PointCloud::Ptr cloud(new PointCloud);
  SplitScans(update.reference_time, image_time, buffers, *cloud, remainder,
             remaining_times, remainder_time);
  update.cloud = std::move(cloud);
  update.timestamp = image_time;
  update.kind = UpdateKind::kLidarInertial;
  return {SyncStatus::kReady};
}

SyncResult Synchronize(FrontendMode mode, double exposure_time,
                       UpdateKind last_update, SensorBuffers& buffers,
                       PointCloud& remainder,
                       std::optional<double>& remainder_time,
                       std::vector<double>& remaining_times,
                       std::optional<double> lidar_coverage_time,
                       SynchronizedUpdate& update) {
  if (mode == FrontendMode::kLidarInertialVisual &&
      last_update == UpdateKind::kLidarInertial) {
    if (buffers.images.empty())
      return {SyncStatus::kWaiting, SyncWaitReason::kImage};
    return SynchronizeLivo(exposure_time, last_update, buffers, remainder,
                           remainder_time, remaining_times, lidar_coverage_time,
                           update);
  }
  if (buffers.point_clouds.empty() &&
      (mode != FrontendMode::kLidarInertialVisual || remainder.empty()))
    return {SyncStatus::kWaiting, SyncWaitReason::kLidar};
  if (!buffers.point_clouds.empty() && IsEmpty(buffers.point_clouds.front())) {
    buffers.point_clouds.pop_front();
    return {SyncStatus::kInvalidCloud};
  }
  if (!buffers.point_clouds.empty() && IsEmpty(buffers.point_clouds.back())) {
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
                             remainder_time, remaining_times,
                             lidar_coverage_time, update);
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
  for (const auto& scan : buffers->point_clouds) {
    if (!IsEmpty(scan)) {
      const double end_time = ScanEndTime(scan);
      if (!lidar_coverage_time_ || end_time > *lidar_coverage_time_)
        lidar_coverage_time_ = end_time;
    }
  }
  const auto result = Synchronize(mode_, exposure_time_, last_update_, *buffers,
                                  remaining_cloud_, remainder_time_,
                                  remaining_times_, lidar_coverage_time_, next);
  wait_reason_ = result.wait_reason;
  if (result.status == SyncStatus::kReady) {
    last_update_ = next.kind;
    *update = std::move(next);
  }
  return result.status;
}

}  // namespace livo_atlas
