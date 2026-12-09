#include "livo_atlas/core/livo_system.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <exception>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <variant>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/tic_toc.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/core/map_view.h"
#include "livo_atlas/frontend/diagnostics.h"
#include "livo_atlas/frontend/imu/imu_propagation.h"
#include "livo_atlas/frontend/vision/image_options.h"
#include "livo_atlas/mapping/geometry_mapper.h"
#include "livo_atlas/pose_graph/pose_graph.h"
#include "livo_atlas/sensor/lidar_preprocessor.h"
#include "livo_atlas/sensor/synchronizer.h"

namespace livo_atlas {
namespace {

constexpr int kStartupImuLimit = 2000;
constexpr int kStartupImageLimit = 8;
constexpr std::size_t kMaxDispatchBatchSize = 32;

// Preserve the two ROS1 fromSec/toSec stages without importing ROS into this
// ordinary system. The source supplies its whole-second transport range.
double NanosecondTime(double value, const TimestampRange& range) {
  if (!std::isfinite(value) || value < range.minimum ||
      value >= range.maximum) {
    throw std::invalid_argument("corrected IMU timestamp is out of range");
  }
  double whole = std::floor(value);
  auto nanoseconds = std::llround((value - whole) * 1e9);
  if (nanoseconds == 1000000000) {
    ++whole;
    nanoseconds = 0;
  }
  const double result = whole + static_cast<double>(nanoseconds) * 1e-9;
  if (result < range.minimum || result >= range.maximum) {
    throw std::invalid_argument("corrected IMU timestamp is out of range");
  }
  return result;
}

// Keep the newest contiguous suffix. Startup IMU times can still be reversed
// around zero, so consider both endpoints of the timestamp range.
template <typename Sample>
std::size_t TrimStartupSpan(std::deque<Sample>* buffer, double max_span_s) {
  if (buffer->empty()) return 0;
  auto first = buffer->end();
  double earliest = buffer->back().timestamp;
  double latest = earliest;
  while (first != buffer->begin()) {
    const double timestamp = (first - 1)->timestamp;
    earliest = std::min(earliest, timestamp);
    latest = std::max(latest, timestamp);
    if (latest - earliest > max_span_s) break;
    --first;
  }
  const auto dropped = first - buffer->begin();
  buffer->erase(buffer->begin(), first);
  return dropped;
}

std::deque<Imu>::const_iterator FirstUncoveredImu(const std::deque<Imu>& buffer,
                                                  double estimate_time) {
  return std::find_if_not(buffer.begin(), buffer.end(),
                          [estimate_time](const Imu& imu) {
                            return imu.timestamp < estimate_time;
                          });
}

std::size_t DiscardCoveredImu(double estimate_time, std::deque<Imu>* buffer) {
  const auto end = FirstUncoveredImu(*buffer, estimate_time);
  const auto count = static_cast<std::size_t>(end - buffer->begin());
  buffer->erase(buffer->begin(), end);
  return count;
}

template <typename Iterator>
double BufferSpan(Iterator first, Iterator last, double timestamp,
                  bool ordered = true) {
  double earliest = first->timestamp;
  double latest = (last - 1)->timestamp;
  // Startup IMU samples can be out of order before clock correction. The
  // active queue still accepts the legacy ordering across nonpositive times.
  if (!ordered || earliest <= 0) {
    const auto limits =
        std::minmax_element(first, last, [](const auto& lhs, const auto& rhs) {
          return lhs.timestamp < rhs.timestamp;
        });
    earliest = limits.first->timestamp;
    latest = limits.second->timestamp;
  }
  return std::max(latest, timestamp) - std::min(earliest, timestamp);
}

template <typename Iterator>
bool ExceedsBufferLimit(Iterator first, Iterator last, int max_count,
                        double timestamp, double max_span) {
  return first != last && (last - first >= max_count ||
                           !(BufferSpan(first, last, timestamp) <= max_span));
}

template <typename Sample>
bool ExceedsBufferLimit(const std::deque<Sample>& buffer, int max_count,
                        double timestamp, double max_span) {
  return ExceedsBufferLimit(buffer.begin(), buffer.end(), max_count, timestamp,
                            max_span);
}

void LogLioTiming(const LioTiming& timing) {
  const bool first_map = timing.map_build_seconds.has_value();
  LogStageSeconds(first_map ? "lio_first_imu_deskew" : "lio_imu_deskew",
                  timing.imu_deskew_seconds);
  LogStageSeconds(first_map ? "lio_first_cloud_preparation"
                            : "lio_cloud_preparation",
                  timing.cloud_preparation_seconds);
  LogStageSeconds(first_map ? "lio_first_state_estimation"
                            : "lio_state_estimation",
                  timing.state_estimation_seconds);
  LogStageSeconds(first_map ? "lio_first_map_update" : "lio_map_update",
                  timing.map_update_seconds);
  if (first_map) LogStageSeconds("lio_map_build", *timing.map_build_seconds);

  const auto& estimation = timing.estimation;
  LogStageSeconds(first_map ? "lio_first_estimation_setup"
                            : "lio_estimation_setup",
                  estimation.setup_seconds);
  LogStageSeconds(first_map ? "lio_first_residual_preparation"
                            : "lio_residual_preparation",
                  estimation.residual_preparation_seconds);
  LogStageSeconds(first_map ? "lio_first_residual_search"
                            : "lio_residual_search",
                  estimation.residual_search_seconds);
  LogStageSeconds(first_map ? "lio_first_jacobian" : "lio_jacobian",
                  estimation.jacobian_seconds);
  LogStageSeconds(first_map ? "lio_first_ekf_update" : "lio_ekf_update",
                  estimation.ekf_update_seconds);
  LogLioIterations(estimation.iterations);
}

void LogVioTiming(const VioTiming& timing) {
  LogStageSeconds("vio_imu", timing.imu_seconds);
  LogStageSeconds("vio_image_preparation", timing.image_preparation_seconds);
  LogStageSeconds("vio_map_retrieval", timing.map_retrieval_seconds);
  LogStageSeconds("vio_state_estimation", timing.state_estimation_seconds);
  LogStageSeconds("vio_map_update", timing.map_update_seconds);
  LogStageSeconds("vio_visualization", timing.visualization_seconds);
}

}  // namespace

LivoSystem::LivoSystem(SystemOptions options)
    : LivoSystem(std::move(options), {}) {}

LivoSystem::LivoSystem(SystemOptions options,
                       BackendReadyCallback on_backend_ready)
    : LivoSystem(std::move(options), std::move(on_backend_ready), {}) {}

LivoSystem::LivoSystem(SystemOptions options,
                       BackendReadyCallback on_backend_ready,
                       SensorDispatcher::ReadyCallback on_sensor_ready)
    : options_(PrepareSystemOptions(std::move(options))),
      dispatcher_(options_.sensor_buffer, options_.stage_timing,
                  [this](SensorDispatcher::Measurement&& measurement) {
                    return AdmitMeasurement(std::move(measurement));
                  },
                  std::move(on_sensor_ready)),
      synchronizer_(options_.frontend_mode(), options_.exposure_time),
      frontend_(options_.frontend),
      colorizer_(options_.colorizer),
      keyframe_selector_(options_.frontend_mode(), options_.keyframes),
      pose_graph_(options_.keyframes.enabled
                      ? std::make_unique<pose_graph::PoseGraph>(
                            options_, std::move(on_backend_ready))
                      : nullptr),
      writer_(options_.exporter) {
  if (options_.stage_timing) InitializeStageTimings();
  const auto& pre = options_.preprocess;
  preprocess_.Configure(pre.features, pre.lidar_type, pre.blind,
                        pre.point_filter);
  preprocess_.N_SCANS = pre.scan_lines;
  if (pose_graph_) committed_keyframes_ = pose_graph_->InitialReadView();
  if (options_.submaps.enabled && options_.submap_mode == SubmapMode::kOnline)
    frozen_poses_ = std::make_shared<const PoseSnapshot>();
  if (options_.geometry.enabled) {
    geometry_ = std::make_unique<GeometryMapper>(
        options_.geometry, [this](std::uint64_t id) {
          return committed_keyframes_->ReadBodyCloud(
              id, options_.geometry.max_points_per_keyframe);
        });
  }
}

bool LivoSystem::Enqueue(SensorDispatcher::Measurement measurement) {
  return dispatcher_.Add(std::move(measurement));
}

void LivoSystem::FailInput(std::exception_ptr error) {
  dispatcher_.Fail(std::move(error));
}

void LivoSystem::RethrowInputFailure() const {
  dispatcher_.RethrowFailure();
}

bool LivoSystem::HasPendingInput() const { return dispatcher_.HasPending(); }

SensorDispatcher::QueueStats LivoSystem::GetSensorQueueStats() const {
  return dispatcher_.GetStats();
}

bool LivoSystem::AdmitMeasurement(SensorDispatcher::Measurement&& measurement) {
  if (const auto* scan = std::get_if<LidarScan>(&measurement)) {
    return AddLidar(*scan);
  }
  if (auto* imu = std::get_if<Imu>(&measurement)) {
    try {
      return AddImu(std::move(*imu));
    } catch (const std::invalid_argument& error) {
      if (session_error_) throw;
      LOG(WARNING) << error.what();
      return false;
    }
  }
  return AddImage(std::move(std::get<TimedImage>(measurement)));
}

void LivoSystem::SampleSensorQueuePeaks() {
  const auto counts = GetSensorBufferCounts();
  dispatcher_.SampleCombinedPeaks(
      {counts.lidar, counts.imu + counts.propagation_imu, counts.image});
}

bool LivoSystem::DispatchAfterSyncWait(
    const SensorDispatcher::CapacityCheck& would_exceed) {
  using DispatchStatus = SensorDispatcher::DispatchStatus;
  std::optional<Sensor> needed;
  switch (synchronizer_.wait_reason()) {
    case SyncWaitReason::kLidar:
    case SyncWaitReason::kLidarCoverage:
      needed = Sensor::kLidar;
      break;
    case SyncWaitReason::kImu:
    case SyncWaitReason::kImuCoverage:
      needed = Sensor::kImu;
      break;
    case SyncWaitReason::kImage:
      needed = Sensor::kImage;
      break;
    case SyncWaitReason::kNone:
      break;
  }
  // Driver correction uses the latest admitted LiDAR to anchor each IMU.
  if (needed && (!options_.driver_fix || *needed == Sensor::kImage) &&
      dispatcher_.DispatchOne(*needed, would_exceed) ==
          DispatchStatus::kDispatched) {
    return true;
  }
  // Admission reports a true overflow or rejects an invalid head sample.
  return dispatcher_.DispatchOne() == DispatchStatus::kDispatched;
}

SensorStep LivoSystem::ProcessSensors(const ResultCallback& callback) {
  if (session_error_) std::rethrow_exception(session_error_);
  using DispatchStatus = SensorDispatcher::DispatchStatus;
  const SensorDispatcher::CapacityCheck would_exceed =
      [this](const auto& measurement) {
        return WouldExceedInputLimit(measurement);
      };
  auto dispatch = DispatchStatus::kEmpty;
  std::size_t dispatched = 0;
  for (; dispatched < kMaxDispatchBatchSize; ++dispatched) {
    dispatch = dispatcher_.DispatchOne(would_exceed);
    if (dispatch != DispatchStatus::kDispatched) break;
  }
  if (dispatched != 0) SampleSensorQueuePeaks();

  const auto sync_status = Update(callback);
  bool dispatched_after_wait = false;
  if (dispatch == DispatchStatus::kDeferred &&
      sync_status == SyncStatus::kWaiting) {
    dispatched_after_wait = DispatchAfterSyncWait(would_exceed);
    SampleSensorQueuePeaks();
  }
  return {sync_status, sync_status != SyncStatus::kWaiting ||
                           dispatched_after_wait || dispatcher_.HasPending()};
}

void LivoSystem::DrainSensors(const ResultCallback& callback) {
  if (session_error_) std::rethrow_exception(session_error_);
  dispatcher_.Close();
  using DispatchStatus = SensorDispatcher::DispatchStatus;
  const SensorDispatcher::CapacityCheck would_exceed =
      [this](const auto& measurement) {
        return WouldExceedInputLimit(measurement);
      };
  try {
    RethrowInputFailure();
    // The fixed tail can synchronize as it is admitted, even with tight
    // sensor-count and timestamp-span limits.
    while (true) {
      if (Update(callback) == SyncStatus::kWaiting) {
        const auto dispatch = dispatcher_.DispatchOne(would_exceed);
        if (dispatch == DispatchStatus::kEmpty) break;
        if (dispatch == DispatchStatus::kDeferred) {
          DispatchAfterSyncWait(would_exceed);
        }
      }
      SampleSensorQueuePeaks();
    }
  } catch (...) {
    RecordFailure(std::current_exception());
    throw;
  }
}

void LivoSystem::CloseSensorInput() {
  const bool was_open = dispatcher_.Close();
  RethrowInputFailure();
  if (!was_open) return;
  const auto stats = dispatcher_.GetStats();
  // An enqueued sample can be waiting for synchronization after dispatch.
  if (std::any_of(stats.begin(), stats.end(),
                  [](const auto& sensor) { return sensor.peak != 0; })) {
    DrainSensors();
  }
}

void LivoSystem::RethrowFailure() {
  if (session_error_) std::rethrow_exception(session_error_);
  try {
    RethrowInputFailure();
  } catch (...) {
    RecordFailure(std::current_exception());
    std::rethrow_exception(session_error_);
  }
  if (pose_graph_) {
    try {
      pose_graph_->RethrowFailure();
    } catch (...) {
      HandleBackendReady();
      throw;
    }
  }
}

void LivoSystem::CheckInputOpen() {
  RethrowFailure();
  if (input_sealed_) throw std::logic_error("System input has been sealed");
}

template <typename Sample>
void LivoSystem::CheckBufferLimit(const char* name,
                                  const std::deque<Sample>& buffer,
                                  int max_count, double timestamp) {
  const double max_span = options_.sensor_buffer.max_span_s;
  if (!ExceedsBufferLimit(buffer, max_count, timestamp, max_span)) return;
  const double oldest = buffer.front().timestamp;
  const double span = BufferSpan(buffer.begin(), buffer.end(), timestamp);
  std::ostringstream message;
  message << std::setprecision(std::numeric_limits<double>::max_digits10)
          << "sensor_buffer overflow in " << name << " queue"
          << " queued=" << buffer.size() << " max_count=" << max_count
          << " oldest_timestamp=" << oldest << " new_timestamp=" << timestamp
          << " span_s=" << span << " max_span_s=" << max_span;
  RecordFailure(std::make_exception_ptr(std::overflow_error(message.str())));
  std::rethrow_exception(session_error_);
}

template <typename Sample>
void LivoSystem::RecordBufferPeak(const std::deque<Sample>& buffer,
                                 BufferPeak* peak, bool ordered) {
  if (!options_.stage_timing || buffer.empty()) return;
  peak->count = std::max(peak->count, buffer.size());
  peak->span_s =
      std::max(peak->span_s, BufferSpan(buffer.begin(), buffer.end(),
                                        buffer.back().timestamp, ordered));
}

void LivoSystem::ReportBufferPeaks() const {
  if (!options_.stage_timing) return;
  const auto log = [](const char* queue, const BufferPeak& peak) {
    LOG(INFO) << "livo_atlas sensor_buffer_peak queue=" << queue
              << " count=" << peak.count << " span_s=" << std::fixed
              << std::setprecision(9) << peak.span_s;
  };
  log("lidar", lidar_peak_);
  log("imu", imu_peak_);
  log("image", image_peak_);
  log("imu_propagation", propagation_peak_);
  log("startup_imu", startup_imu_peak_);
  log("startup_image", startup_image_peak_);
}

bool LivoSystem::AddLidar(const LidarScan& scan) {
  CheckInputOpen();
  if (!options_.lidar_enabled || !std::isfinite(scan.timestamp)) return false;
  TimedPointCloud measurement{scan.timestamp, PointCloud::Ptr(new PointCloud)};
  const auto start = StartTiming(options_.stage_timing);
  preprocess_.Process(scan, measurement.cloud.get());
  LogStageTiming("lidar_preprocess", start);
  if (measurement.cloud->empty() ||
      (measurement.cloud->size() == 1 &&
       options_.frontend_mode() == FrontendMode::kLidarInertial)) {
    return false;
  }
  if (last_lidar_time_ && scan.timestamp < *last_lidar_time_) {
    ++lidar_rollback_rejections_;
    return false;
  }
  if (!have_first_lidar_ && scan.timestamp >= 0) {
    AcceptLidarAnchor(std::move(measurement));
    have_first_lidar_ = true;
  } else {
    CheckBufferLimit("LiDAR", buffers_.point_clouds,
                     options_.sensor_buffer.max_lidar_scans, scan.timestamp);
    buffers_.point_clouds.push_back(std::move(measurement));
  }
  last_lidar_time_ = scan.timestamp;
  RecordBufferPeak(buffers_.point_clouds, &lidar_peak_);
  return true;
}

bool LivoSystem::AddImu(Imu measurement) {
  CheckInputOpen();
  if (!options_.frontend.imu.enabled ||
      (!have_first_lidar_ && !options_.buffer_before_first_lidar))
    return false;
  if (!measurement.linear_acceleration.allFinite() ||
      !measurement.angular_velocity.allFinite()) {
    return false;
  }
  measurement.timestamp =
      NanosecondTime(measurement.timestamp - options_.imu_time_offset,
                     options_.imu_time_range);
  const auto& limits = options_.sensor_buffer;
  if (!have_first_lidar_) {
    startup_imu_.push_back(std::move(measurement));
    ++startup_stats_.buffered_imu;
    const auto capacity = std::min(kStartupImuLimit, limits.max_imu_samples);
    if (startup_imu_.size() > static_cast<std::size_t>(capacity)) {
      startup_imu_.pop_front();
      ++startup_stats_.evicted_imu;
    }
    RecordBufferPeak(startup_imu_, &startup_imu_peak_, /*ordered=*/false);
    return true;
  }
  const auto corrected =
      CorrectImuTimestamp(*last_lidar_time_, last_imu_time_, &measurement);
  if (!corrected) return false;
  const bool propagate = options_.propagate_imu &&
                         !frontend_.imu_needs_initialization();
  BufferImu(measurement, propagate);
  RecordBufferPeak(buffers_.imu, &imu_peak_);
  if (propagate) RecordBufferPeak(propagation_buffer_, &propagation_peak_);
  last_imu_time_ = buffers_.latest_imu_time = *corrected;
  return true;
}

void LivoSystem::BufferImu(const Imu& measurement, bool propagate) {
  const int capacity = options_.sensor_buffer.max_imu_samples;
  CheckBufferLimit("IMU", buffers_.imu, capacity, measurement.timestamp);
  const bool retain_for_propagation =
      propagate &&
      (!has_estimate_ || measurement.timestamp >= latest_estimate_time_);
  if (retain_for_propagation) {
    if (has_estimate_) {
      propagation_begin_ +=
          DiscardCoveredImu(latest_estimate_time_, &propagation_buffer_);
    }
    CheckBufferLimit("IMU propagation", propagation_buffer_, capacity,
                     measurement.timestamp);
  }
  buffers_.imu.push_back(measurement);
  if (retain_for_propagation) {
    try {
      propagation_buffer_.push_back(measurement);
    } catch (...) {
      buffers_.imu.pop_back();
      throw;
    }
  }
}

std::optional<double> LivoSystem::CorrectImuTimestamp(
    double lidar_time, double previous_imu_time, Imu* measurement) const {
  double timestamp = measurement->timestamp;
  if (options_.driver_fix) timestamp += std::round(lidar_time - timestamp);
  if (previous_imu_time > 0 && timestamp < previous_imu_time) {
    return std::nullopt;
  }
  measurement->timestamp = NanosecondTime(timestamp, options_.imu_time_range);
  return timestamp;
}

void LivoSystem::AcceptLidarAnchor(TimedPointCloud measurement) {
  // Correct the staged IMU samples with the first nonnegative LiDAR time.
  std::deque<Imu> imu_buffer;
  double imu_time = last_imu_time_;
  std::size_t rejected = 0;
  for (auto imu : startup_imu_) {
    try {
      const auto corrected =
          CorrectImuTimestamp(measurement.timestamp, imu_time, &imu);
      if (!corrected) {
        ++rejected;
        continue;
      }
      imu_buffer.push_back(imu);
      imu_time = *corrected;
    } catch (const std::invalid_argument&) {
      ++rejected;
    }
  }
  buffers_.point_clouds.push_back(std::move(measurement));
  const auto& limits = options_.sensor_buffer;
  // Keep the anchor and the newest usable scans from the negative-time prefix.
  TrimStartupSpan(&buffers_.point_clouds, limits.max_span_s);
  if (buffers_.point_clouds.size() >
      static_cast<std::size_t>(limits.max_lidar_scans)) {
    buffers_.point_clouds.pop_front();
  }
  startup_stats_.evicted_imu += TrimStartupSpan(&imu_buffer, limits.max_span_s);
  startup_stats_.evicted_images +=
      TrimStartupSpan(&buffers_.images, limits.max_span_s);
  startup_stats_.rejected_imu += rejected;
  startup_imu_.clear();
  buffers_.imu.swap(imu_buffer);
  last_imu_time_ = buffers_.latest_imu_time = imu_time;
  RecordBufferPeak(buffers_.imu, &imu_peak_);
  RecordBufferPeak(buffers_.images, &image_peak_);
}

bool LivoSystem::AddImage(TimedImage measurement) {
  CheckInputOpen();
  if (!options_.image_enabled || !std::isfinite(measurement.timestamp))
    return false;
  if (options_.hilti && ++image_count_ % 4 != 0) return false;
  const double timestamp = measurement.timestamp;
  if (std::abs(timestamp - last_image_time_) < 0.001 ||
      (!have_first_lidar_ && !options_.buffer_before_first_lidar) ||
      timestamp < last_image_time_ || timestamp - last_image_time_ < 0.02) {
    return false;
  }
  const int max_images = options_.sensor_buffer.max_images;
  if (have_first_lidar_) {
    CheckBufferLimit("image", buffers_.images, max_images, timestamp);
  }
  buffers_.images.push_back(std::move(measurement));
  if (!have_first_lidar_) {
    ++startup_stats_.buffered_images;
    const auto capacity = std::min(kStartupImageLimit, max_images);
    if (buffers_.images.size() > static_cast<std::size_t>(capacity)) {
      buffers_.images.pop_front();
      ++startup_stats_.evicted_images;
    }
    RecordBufferPeak(buffers_.images, &startup_image_peak_);
  } else {
    RecordBufferPeak(buffers_.images, &image_peak_);
  }
  last_image_time_ = timestamp;
  return true;
}

StartupBufferStats LivoSystem::GetStartupBufferStats() const noexcept {
  auto stats = startup_stats_;
  stats.pending_imu = startup_imu_.size();
  stats.pending_images = have_first_lidar_ ? 0 : buffers_.images.size();
  return stats;
}

SensorBufferCounts LivoSystem::GetSensorBufferCounts() const noexcept {
  return {buffers_.point_clouds.size(),
          buffers_.imu.size() + startup_imu_.size(), buffers_.images.size(),
          propagation_buffer_.size()};
}

bool LivoSystem::WouldExceedInputLimit(
    const SensorDispatcher::Measurement& measurement) const {
  return std::visit(
      [this](const auto& sample) { return WouldExceedInputLimit(sample); },
      measurement);
}

bool LivoSystem::WouldExceedInputLimit(const LidarScan& scan) const {
  const auto& limits = options_.sensor_buffer;
  return (!last_lidar_time_ || scan.timestamp >= *last_lidar_time_) &&
         (have_first_lidar_ || scan.timestamp < 0) &&
         ExceedsBufferLimit(buffers_.point_clouds, limits.max_lidar_scans,
                            scan.timestamp, limits.max_span_s);
}

bool LivoSystem::WouldExceedInputLimit(const Imu& imu) const {
  if (!have_first_lidar_ ||
      (buffers_.imu.empty() && propagation_buffer_.empty())) {
    return false;
  }
  auto corrected = imu;
  try {
    corrected.timestamp = NanosecondTime(
        imu.timestamp - options_.imu_time_offset, options_.imu_time_range);
    if (!CorrectImuTimestamp(*last_lidar_time_, last_imu_time_, &corrected)) {
      return false;
    }
  } catch (const std::invalid_argument&) {
    return false;
  }
  const auto& limits = options_.sensor_buffer;
  if (ExceedsBufferLimit(buffers_.imu, limits.max_imu_samples,
                         corrected.timestamp, limits.max_span_s)) {
    return true;
  }
  if (!options_.propagate_imu || frontend_.imu_needs_initialization() ||
      (has_estimate_ && corrected.timestamp < latest_estimate_time_)) {
    return false;
  }
  const auto& propagation = propagation_buffer_;
  if (!ExceedsBufferLimit(propagation, limits.max_imu_samples,
                          corrected.timestamp, limits.max_span_s)) {
    return false;
  }
  return !has_estimate_ ||
         ExceedsBufferLimit(
             FirstUncoveredImu(propagation, latest_estimate_time_),
             propagation.end(), limits.max_imu_samples, corrected.timestamp,
             limits.max_span_s);
}

bool LivoSystem::WouldExceedInputLimit(const TimedImage& image) const {
  const auto& limits = options_.sensor_buffer;
  return have_first_lidar_ && image.timestamp - last_image_time_ >= 0.02 &&
         ExceedsBufferLimit(buffers_.images, limits.max_images, image.timestamp,
                            limits.max_span_s);
}

SyncStatus LivoSystem::Update(const ResultCallback& callback) {
  RethrowInputFailure();
  HandleBackendReady();
  CheckInputOpen();
  const bool stage_timing = options_.stage_timing;
  TicToc update_timer(stage_timing);
  SynchronizedUpdate update;
  const auto status =
      synchronizer_.TrySynchronize(&buffers_, frontend_.estimate_time(), &update);
  if (status != SyncStatus::kReady) return status;
  const double synchronization_seconds = update_timer.Toc() / 1000.0;

  const bool lidar_update = update.kind == UpdateKind::kLidarOnly ||
                            update.kind == UpdateKind::kLidarInertial;
  LioTiming lio_timing;
  VioTiming vio_timing;
  TicToc estimator_timer;
  const auto result = frontend_.Process(
      update, stage_timing && lidar_update ? &lio_timing : nullptr,
      stage_timing && !lidar_update ? &vio_timing : nullptr);
  const double frontend_seconds = estimator_timer.Toc() / 1000.0;
  TimingUpdateScope timing_update(stage_timing && result.updated, lidar_update);
  if (result.updated && options_.propagate_imu) {
    latest_estimate_ = result.estimate;
    latest_estimate_time_ = result.timestamp;
    estimate_needs_replay_ = has_estimate_ = true;
  }
  TicToc output_timer(stage_timing);
  const auto colored_cloud = colorizer_.Process(result);
  const double colorization_seconds = output_timer.Toc() / 1000.0;
  if (stage_timing) output_timer.Tic();
  writer_.Write(result, colored_cloud);
  const double export_seconds = output_timer.Toc() / 1000.0;
  if (pose_graph_ && keyframe_selector_.Select(result)) {
    try {
      AppendKeyframe(std::make_shared<const Keyframe>(
          CaptureKeyframe(next_keyframe_id_, result)));
    } catch (...) {
      RecordFailure(std::current_exception());
      throw;
    }
  }
  if (result.updated && callback) {
    callback(result, colored_cloud, frontend_seconds);
  }
  if (stage_timing) {
    const double update_seconds = update_timer.Toc() / 1000.0;
    LogStageSeconds("synchronization", synchronization_seconds);
    LogStageSeconds("frontend_process", frontend_seconds);
    LogStageSeconds("cloud_colorization", colorization_seconds);
    LogStageSeconds("frontend_export", export_seconds);
    LogStageSeconds("frontend_update_total", update_seconds);
    if (result.updated) {
      if (lidar_update) {
        LogLioTiming(lio_timing);
      } else {
        LogVioTiming(vio_timing);
      }
    }
  }
  return status;
}

void LivoSystem::ProcessAvailable(const ResultCallback& callback) {
  while (Update(callback) != SyncStatus::kWaiting) {
  }
  WaitForKeyframes();
}

void LivoSystem::WaitForKeyframes() {
  if (!pose_graph_) return;
  while (committed_keyframes_->frame_count() < next_keyframe_id_) {
    HandleBackendReady();
    if (committed_keyframes_->frame_count() < next_keyframe_id_)
      pose_graph_->Wait();
  }
}

std::exception_ptr LivoSystem::WaitForControl(
    const pose_graph::ControlReceipt& receipt) {
  for (;;) {
    HandleBackendReady();
    if (auto result = pose_graph_->CheckControl(receipt)) {
      // The receipt may have arrived just after the first publication check.
      HandleBackendReady();
      return *result;
    }
    pose_graph_->Wait(&receipt);
  }
}

void LivoSystem::SealInput() {
  try {
    CloseSensorInput();
    HandleBackendReady();
    if (input_sealed_) return;
    if (pose_graph_) WaitForControl(*pose_graph_->SealInput());
    if (!have_first_lidar_) {
      startup_imu_.clear();
      buffers_.images.clear();
    }
    input_sealed_ = true;
  } catch (...) {
    RecordFailure(std::current_exception());
    HandleBackendReady();
    throw;
  }
}

void LivoSystem::Finish() {
  if (IsFinished()) return;
  try {
    CloseSensorInput();
    HandleBackendReady();
    if (!options_.loop_closure) writer_.Finish();
    SealInput();
    if (pose_graph_) {
      for (;;) {
        HandleBackendReady();
        if (pose_graph_->Drained()) break;
        pose_graph_->Wait();
      }
    }
    if (options_.loop_closure) writer_.Finish();
    if (pose_graph_) {
      WaitForControl(*pose_graph_->FinishArchive());
      pose_graph_->Stop();
    }
    ReportBufferPeaks();
    const auto colorizer_stats = colorizer_.GetStats();
    if (options_.stage_timing || colorizer_stats.dropped_points != 0) {
      LOG(INFO) << "livo_atlas colorizer_buffer"
                << " max_pending_points="
                << options_.colorizer.max_pending_points
                << " pending_points=" << colorizer_stats.pending_points
                << " peak_pending_points="
                << colorizer_stats.peak_pending_points
                << " dropped_points=" << colorizer_stats.dropped_points;
    }
    finished_ = true;
  } catch (...) {
    RecordFailure(std::current_exception());
    if (pose_graph_) {
      pose_graph_->Stop();
      // A write that was already running when the owner failed can finish.
      // Keep its committed view and preserve the first exception.
      try {
        auto progress = pose_graph_->TakeProgress();
        if (progress.commit) ApplyArchiveCommit(std::move(*progress.commit));
      } catch (...) {
      }
    }
    std::rethrow_exception(session_error_);
  }
}

bool LivoSystem::IsFinished() const noexcept {
  return finished_ && !session_error_;
}

void LivoSystem::AppendKeyframe(std::shared_ptr<const Keyframe> keyframe) {
  try {
    pose_graph_->AddKeyframe(std::move(keyframe));
    ++next_keyframe_id_;
  } catch (...) {
    RecordFailure(std::current_exception());
    HandleBackendReady();
    throw;
  }
}

void LivoSystem::CheckOnlineMapping() const {
  if (!frozen_poses_) throw std::logic_error("Online submaps are not enabled");
}

void LivoSystem::CheckCallbackRegistration() {
  CheckInputOpen();
  if (next_keyframe_id_)
    throw std::logic_error("Register online callback before processing frames");
}

void LivoSystem::SetOnlineSubmapDeltaCallback(
    OnlineSubmapDeltaCallback callback) {
  CheckOnlineMapping();
  if (callback) CheckCallbackRegistration();
  submap_delta_callback_ = std::move(callback);
}

void LivoSystem::ApplyPoseUpdate(const PoseUpdate& update) {
  HandleBackendReady();
  CheckOnlineMapping();
  if (finished_) throw std::logic_error("Online mapping has finished");
  if (options_.loop_closure)
    throw std::logic_error("Pose graph owns loop pose updates");
  std::exception_ptr rejection;
  try {
    rejection = WaitForControl(*pose_graph_->ApplyPoseUpdate(update));
  } catch (...) {
    RecordFailure(std::current_exception());
    HandleBackendReady();
    throw;
  }
  if (rejection) std::rethrow_exception(rejection);
}

void LivoSystem::RecordFailure(std::exception_ptr error) noexcept {
  if (!session_error_ && error) {
    dispatcher_.Close();
    // Once closed, producers can no longer replace the ingress failure.
    try {
      RethrowInputFailure();
    } catch (...) {
      error = std::current_exception();
    }
    session_error_ = pose_graph_ ? pose_graph_->Cancel(std::move(error))
                                 : std::move(error);
  }
}

void LivoSystem::HandleBackendReady() {
  try {
    if (pose_graph_) {
      auto progress = pose_graph_->TakeProgress();
      if (progress.failure) RecordFailure(std::move(progress.failure));
      if (progress.commit) ApplyArchiveCommit(std::move(*progress.commit));
    }
    if (session_error_) std::rethrow_exception(session_error_);
  } catch (...) {
    RecordFailure(std::current_exception());
    std::rethrow_exception(session_error_);
  }
}

void LivoSystem::ApplyArchiveCommit(pose_graph::ArchiveCommit commit) {
  if (commit.submaps) {
    auto& update = *commit.submaps;
    if (update.keyframe) {
      appended_poses_.push_back({update.keyframe->id, *update.appended_pose});
    } else if (update.poses) {
      frozen_poses_ = update.poses;
      appended_poses_.clear();
    }
    committed_frontier_ = update.frontier;
    map_correction_ = commit.correction;
    for (const auto& revision : update.revisions) {
      const auto id = revision.primary.id;
      if (id == committed_submaps_.size()) {
        committed_submaps_.push_back(revision);
      } else {
        committed_submaps_[id] = revision;
      }
    }
    geometry_dirty_ = true;
  }
  committed_keyframes_ = std::move(commit.keyframes);
  if (commit.submaps && submap_delta_callback_) {
    submap_delta_callback_(*commit.submaps);
  }
  pose_graph_->AcknowledgeCommit();
}

GeometrySubmap LivoSystem::GetGeometrySubmap(std::uint64_t id) {
  if (session_error_) std::rethrow_exception(session_error_);
  if (!geometry_) throw std::logic_error("Geometry submaps are not enabled");
  if (id >= committed_submaps_.size())
    throw std::out_of_range("Unknown geometry submap ID");
  if (geometry_dirty_) {
    geometry_->Update(committed_submaps_, GetPoseSnapshot());
    geometry_dirty_ = false;
  }
  return geometry_->GetSubmap(id);
}

GeometryCacheStats LivoSystem::GetGeometryStats() const {
  if (!geometry_) throw std::logic_error("Geometry submaps are not enabled");
  return geometry_->GetStats();
}

std::optional<PropagationResult> LivoSystem::PropagateLatest() {
  CheckInputOpen();
  if (frontend_.imu_needs_initialization() || !has_estimate_) return {};
  if (estimate_needs_replay_) {
    propagated_ = latest_estimate_;
    propagation_begin_ +=
        DiscardCoveredImu(latest_estimate_time_, &propagation_buffer_);
    next_propagation_ = propagation_begin_;
    last_propagation_offset_s_ = 0;
    estimate_needs_replay_ = false;
  }
  const auto end = propagation_begin_ + propagation_buffer_.size();
  if (next_propagation_ == end) return {};
  for (; next_propagation_ < end; ++next_propagation_) {
    Propagate(propagation_buffer_[next_propagation_ - propagation_begin_]);
  }
  return PropagationResult{propagation_buffer_.back().timestamp, propagated_};
}

void LivoSystem::Propagate(const Imu& measurement) {
  const double propagation_offset_s =
      measurement.timestamp - latest_estimate_time_;
  PropagateImu(&propagated_, propagation_offset_s - last_propagation_offset_s_,
               measurement.linear_acceleration, measurement.angular_velocity,
               frontend_.imu_mean_acceleration_norm());
  last_propagation_offset_s_ = propagation_offset_s;
}

LivoSystem::~LivoSystem() {
  if (pose_graph_) pose_graph_->Stop();
}

PoseFrontier LivoSystem::GetPoseFrontier() const {
  CheckOnlineMapping();
  return committed_frontier_;
}

SlamStatus LivoSystem::GetSlamStatus() const {
  SlamStatus status;
  status.wait_reason = synchronizer_.wait_reason();
  status.failed = session_error_ || dispatcher_.failed();
  status.lidar_rollback_rejections = lidar_rollback_rejections_;
  if (frozen_poses_) status.pose_frontier = committed_frontier_;
  if (pose_graph_) {
    const auto queue = pose_graph_->GetQueueStatus();
    status.pending_keyframes = queue.pending_keyframes;
    status.oldest_backend_wait = queue.oldest_wait;
    status.failed = status.failed || queue.failed;
    if (queue.budget_reached) {
      status.loop_state = LoopState::kBudgetReached;
    } else if (options_.loop_closure) {
      status.loop_state = options_.loop_closure->pose_graph_enabled
                              ? LoopState::kOptimizing
                              : LoopState::kDetecting;
    }
  }
  if (status.failed) status.loop_state = LoopState::kFailed;
  return status;
}

std::shared_ptr<const PoseSnapshot> LivoSystem::GetPoseSnapshot() const {
  CheckOnlineMapping();
  if (appended_poses_.empty()) return frozen_poses_;
  auto snapshot = std::make_shared<PoseSnapshot>(*frozen_poses_);
  snapshot->poses.insert(snapshot->poses.end(), appended_poses_.begin(),
                         appended_poses_.end());
  snapshot->frame_count = committed_frontier_.frame_count;
  return snapshot;
}

std::shared_ptr<const MapView> LivoSystem::CaptureMapView() const {
  if (session_error_) {
    std::rethrow_exception(session_error_);
  }
  if (pose_graph_) {
    pose_graph_->RethrowFailure();
  }
  RethrowInputFailure();
  CheckOnlineMapping();
  return std::make_shared<const MapView>(
      MapView{options_.frontend.calibration, GetKeyframeReadView(),
              committed_submaps_, GetPoseSnapshot()});
}

MapCorrection LivoSystem::GetMapCorrection() const {
  CheckOnlineMapping();
  if (!map_correction_)
    throw std::invalid_argument(
        "Map correction requires a projected optimized anchor");
  if (!map_correction_->map_from_odom.rotation.allFinite() ||
      !map_correction_->map_from_odom.translation.allFinite())
    throw std::invalid_argument("Derived map correction must be finite");
  return *map_correction_;
}

KeyframeReadView LivoSystem::GetKeyframeReadView() const {
  if (!committed_keyframes_)
    throw std::logic_error("Keyframe storage is not enabled");
  return *committed_keyframes_;
}

std::optional<LoopSessionStats> LivoSystem::GetLoopStats() const {
  if (!options_.loop_closure) return std::nullopt;
  auto stats = pose_graph_->GetStats();
  // A durable pose can be waiting for delivery while the owner reads the
  // previous snapshot. Expose the counts of that same delivered frontier.
  if (stats.accepted > committed_frontier_.version) {
    stats.completed -= stats.accepted - committed_frontier_.version;
    stats.accepted = committed_frontier_.version;
  }
  stats.pose_version = committed_frontier_.version;
  stats.frame_count = committed_frontier_.frame_count;
  return stats;
}

}  // namespace livo_atlas
