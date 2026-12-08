#include "livo_atlas/app/livo_node.h"

#include <atomic>
#include <chrono>
#include <exception>
#include <iomanip>
#include <memory>
#include <optional>
#include <thread>
#include <utility>

#if LIVO_ATLAS_ROS_VERSION == 1
#include <ros/spinner.h>
#else
#include <rclcpp/executors/multi_threaded_executor.hpp>
#endif

#include "livo_atlas/app/shutdown_signal.h"
#include "livo_atlas/common/logging.h"

namespace livo_atlas::app {
namespace {

using ros_detail::ProcessingCallbacks;
using ros_detail::ProcessingEvent;
using ros_detail::RunProcessing;

constexpr auto kStopCheckInterval = std::chrono::milliseconds(5);
constexpr auto kSubmapListInterval = std::chrono::seconds(1);
constexpr auto kSlamStatusInterval = std::chrono::seconds(1);
constexpr bool kUseSteadyImuClock = LIVO_ATLAS_ROS_VERSION == 2;

LivoConfig ValidateConfig(LivoConfig config) {
  // Reject invalid Gaussian paths before the system creates its archive.
  GaussianMapping::ValidateConfig(config);
  return config;
}

void LogLoopStats(const LivoSystem& system, const LivoConfig& config) {
  if (const auto stats = system.GetLoopStats()) {
    const auto& s = *stats;
    LOG(INFO) << "livo_atlas loops: frames=" << s.frame_count
              << " pose_version=" << s.pose_version
              << " submitted=" << s.submitted << " completed=" << s.completed
              << " rejected=" << s.rejected << " accepted=" << s.accepted
              << " stale=" << s.stale << " skipped=" << s.skipped
              << " resource_limited=" << s.resource_limited
              << " peak_work_payloads=" << s.peak_work_payloads
              << " peak_pending=" << s.peak_pending
              << " peak_queued_keyframes=" << s.peak_queued_keyframes;
    if (!config.system.loop_closure->pose_graph_enabled) {
      LOG(INFO) << "livo_atlas loop detection: detected=" << s.detected;
    }
  }
}

void FinishTrajectory(KeyframeTrajectoryWorker& trajectory) {
  trajectory.Finish();
  const auto s = trajectory.GetStats();
  // Delivery means the SDK consumer returned, including after ROS stopped.
  LOG(INFO) << std::setprecision(9)
            << "livo_atlas trajectory: observed=" << s.observed
            << " submitted=" << s.submitted << " coalesced=" << s.coalesced
            << " delivered=" << s.delivered
            << " resource_limited=" << s.resource_limited
            << " failed=" << s.failed << " revision=" << s.last_revision
            << " pose_version=" << s.last_pose_version
            << " frames=" << s.last_frame_count
            << " peak_work_payloads=" << s.peak_work_payloads
            << " peak_pending=" << s.peak_pending
            << " timestamp_reads=" << s.timestamp_reads
            << " max_observe_seconds=" << s.max_observe_seconds
            << " max_poll_seconds=" << s.max_poll_seconds
            << " max_worker_seconds=" << s.max_worker_seconds
            << " last_latency_seconds=" << s.last_latency_seconds;
}

void FinishGeometry(GeometryMapWorker& geometry) {
  geometry.Finish();
  const auto stats = geometry.GetStats();
  LOG(INFO) << std::setprecision(9)
            << "livo_atlas geometry map: observed=" << stats.observed
            << " submitted=" << stats.submitted
            << " coalesced=" << stats.coalesced
            << " delivered=" << stats.delivered
            << " resource_limited=" << stats.resource_limited
            << " failed=" << stats.failed << " revision=" << stats.last_revision
            << " pose_version=" << stats.last_pose_version
            << " frames=" << stats.last_frame_count
            << " optimized_frames=" << stats.last_optimized_frame_count
            << " submaps=" << stats.last_submap_count
            << " source_voxels=" << stats.last_source_voxel_count
            << " points=" << stats.last_point_count
            << " peak_work_payloads=" << stats.peak_work_payloads
            << " peak_pending=" << stats.peak_pending
            << " cache_hits=" << stats.builder.cache_hits
            << " cache_evictions=" << stats.builder.cache_evictions
            << " cache_invalidations=" << stats.builder.cache_invalidations
            << " peak_cached_points=" << stats.builder.peak_cached_points
            << " full_builds=" << stats.builder.cache.full_builds
            << " cloud_reads=" << stats.builder.cache.cloud_reads
            << " timestamp_reads=" << stats.timestamp_reads
            << " max_observe_seconds=" << stats.max_observe_seconds
            << " max_poll_seconds=" << stats.max_poll_seconds
            << " max_worker_seconds=" << stats.max_worker_seconds
            << " last_latency_seconds=" << stats.last_latency_seconds;
}

}  // namespace

LivoNode::LivoNode(std::shared_ptr<RosNode> ros_node, LivoConfig config)
    : ros_node_(std::move(ros_node)),
      config_(ValidateConfig(std::move(config))),
      system_(
          config_.system,
          [this] { events_.Notify(ProcessingEvent::kBackendReady); },
          [this] { events_.Notify(ProcessingEvent::kSensorReady); }),
      diagnostics_(config_.system.stage_timing),
      gaussian_(*ros_node_, system_, config_) {
  if (config_.map_publisher.trajectory.enabled) {
    trajectory_publisher_ =
        std::make_unique<ros_integration::KeyframeTrajectoryPublisher>(
            *ros_node_, config_.map_publisher.map_frame);
    trajectory_worker_ = std::make_unique<KeyframeTrajectoryWorker>(
        system_, config_.map_publisher.trajectory,
        [publisher = trajectory_publisher_.get()](const auto& snapshot) {
          publisher->Publish(snapshot);
        });
  }
  if (config_.map_publisher.geometry.enabled) {
    geometry_publisher_ =
        std::make_unique<ros_integration::GeometryMapPublisher>(
            *ros_node_, config_.map_publisher.map_frame);
    geometry_map_worker_ = std::make_unique<GeometryMapWorker>(
        system_, config_.map_publisher.geometry, config_.system.geometry,
        [publisher = geometry_publisher_.get()](const auto& snapshot) {
          publisher->Publish(snapshot);
        });
  }
  if (config_.map_publisher.submaps_enabled) {
    submap_publisher_ = std::make_unique<ros_integration::SubmapPublisher>(
        *ros_node_, config_.system.geometry, config_.map_publisher.map_frame);
  }
  if (trajectory_worker_ || geometry_map_worker_ || submap_publisher_ ||
      config_.gaussian.enabled) {
    system_.SetOnlineSubmapDeltaCallback(
        [this](const auto& update) { ObserveSubmapDelta(update); });
  }
  SubscribeSensors();
}

void LivoNode::Spin(const ShutdownSignal& shutdown_signal) {
  try {
    RunThreads(shutdown_signal);
    system_.RethrowInputFailure();
    system_.RethrowFailure();
  } catch (...) {
    const auto error = std::current_exception();
    Fail(error);
    system_.RecordFailure(error);
    LogSensorStats();
    throw;
  }
}

bool LivoNode::Finish() {
  // Spin has joined the executor. Release the service before sealing storage.
  submap_publisher_.reset();
  try {
    // Withdraw preview output before terminal backend work can block.
    gaussian_.StopPreview();
    system_.DrainSensors(
        [](const auto& result, const auto&, double frontend_seconds) {
          ros_detail::LogFrontendUpdate(result.kind, frontend_seconds,
                                        /*published=*/false);
        });
  } catch (...) {
    system_.RecordFailure(std::current_exception());
    LogSensorStats();
    throw;
  }
  LogSensorStats();
  system_.Finish();
  LogLoopStats(system_, config_);
  const bool succeeded = gaussian_.Finish(config_.gaussian);
  if (trajectory_worker_) FinishTrajectory(*trajectory_worker_);
  if (geometry_map_worker_) FinishGeometry(*geometry_map_worker_);
  return succeeded;
}

void LivoNode::RunThreads(const ShutdownSignal& shutdown_signal) {
#if LIVO_ATLAS_ROS_VERSION == 1
  const auto middleware_ok = [] { return ros::ok(); };
#else
  const auto middleware_ok = [this] { return context_->is_valid(); };
#endif
  std::atomic<bool> processing_failed{false};
  const auto stop_requested = [&] {
    return shutdown_signal.requested() || !middleware_ok() ||
           processing_failed.load(std::memory_order_relaxed);
  };
  if (stop_requested()) {
    events_.Stop();
    return;
  }

  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const FrontendResult& result,
                                     const ColoredCloud::ConstPtr& cloud,
                                     double frontend_seconds) {
    std::optional<MapCorrection> correction;
    if (config_.map_publisher.enabled && result.kind != UpdateKind::kVisual &&
        middleware_ok()) {
      correction = system_.GetMapCorrection();
    }
    PublishResult(result, cloud, frontend_seconds, correction);
  };
  if (config_.system.propagate_imu) {
    callbacks.on_imu_propagation = [this](const PropagationResult& result) {
      PublishImu(result);
    };
  }
  if (trajectory_worker_ || geometry_map_worker_ || submap_publisher_ ||
      config_.gaussian.enabled || config_.publish_status) {
    // Outputs may have work while sensor synchronization is waiting.
    callbacks.poll_outputs = [this] { PollOutputs(); };
  }

#if LIVO_ATLAS_ROS_VERSION == 1
  ros::Timer imu_propagation_timer;
  if (config_.system.propagate_imu) {
    imu_propagation_timer = ros_node_->createTimer(
        ros::Duration(0.004), [this](const ros::TimerEvent&) {
          events_.Notify(ProcessingEvent::kImuPropagationDue);
        });
  }
  ros::AsyncSpinner executor(config_.executor_threads);
#else
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context_;
  rclcpp::executors::MultiThreadedExecutor executor(executor_options,
                                                    config_.executor_threads);
  executor.add_node(ros_node_);
  // Check again after spin starts in case stop was requested as it began.
  auto stop_timer = ros_node_->create_wall_timer(kStopCheckInterval, [&] {
    if (!stop_requested()) return;
    events_.Stop();
    if (!middleware_ok()) return;
    try {
      executor.cancel();
    } catch (...) {
      if (middleware_ok()) Fail(std::current_exception());
    }
  });
#endif

  if (stop_requested()) {
    events_.Stop();
    return;
  }
  std::thread processing_thread([&] {
    try {
      RunProcessing(system_, events_, callbacks, kUseSteadyImuClock);
    } catch (...) {
      events_.Stop();
      Fail(std::current_exception());
      processing_failed.store(true, std::memory_order_relaxed);
    }
  });
  try {
#if LIVO_ATLAS_ROS_VERSION == 1
    if (!stop_requested()) {
      executor.start();
      while (!stop_requested()) {
        std::this_thread::sleep_for(kStopCheckInterval);
      }
    }
    events_.Stop();
    executor.stop();
#else
    if (!stop_requested()) executor.spin();
    events_.Stop();
#endif
  } catch (...) {
    events_.Stop();
    processing_thread.join();
    throw;
  }
  processing_thread.join();
}

void LivoNode::ObserveSubmapDelta(const OnlineSubmapDelta& update) {
  submap_list_dirty_ = true;
  if (trajectory_worker_) trajectory_worker_->ObserveDelta(update);
  if (geometry_map_worker_) geometry_map_worker_->ObserveDelta(update);
  gaussian_.ObserveDelta(update);
}

void LivoNode::PollOutputs() {
  if (trajectory_worker_) trajectory_worker_->SchedulePendingBuild();
  if (geometry_map_worker_) geometry_map_worker_->SchedulePendingBuild();
  gaussian_.Poll();
  if (!submap_publisher_ && !config_.publish_status) return;
  const auto now = std::chrono::steady_clock::now();
  if (submap_publisher_ && submap_list_dirty_ && now >= next_submap_list_) {
    submap_publisher_->Publish(system_.CaptureMapView());
    next_submap_list_ = now + kSubmapListInterval;
    submap_list_dirty_ = false;
  }
  if (config_.publish_status && now >= next_status_publish_) {
    PublishSlamStatus(system_.GetSlamStatus());
    next_status_publish_ = now + kSlamStatusInterval;
  }
}

void LivoNode::LogSensorStats() const {
  diagnostics_.LogSensorStats(system_);
}

}  // namespace livo_atlas::app
