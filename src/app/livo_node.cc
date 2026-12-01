#include "app/livo_node.h"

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

#include "app/shutdown_signal.h"
#include "livo_atlas/common/logging.h"

namespace livo_atlas::app {
namespace {

using ros_detail::ProcessingCallbacks;
using ros_detail::ProcessingEvent;
using ros_detail::RunProcessing;

constexpr auto kStopCheckInterval = std::chrono::milliseconds(5);
constexpr bool kUseSteadyImuClock = LIVO_ATLAS_ROS_VERSION == 2;

RosNodeOptions ValidateNodeOptions(RosNodeOptions options) {
  // Reject invalid Gaussian paths before the system creates its archive.
  GaussianMapping::ValidateConfig(options.livo);
  return options;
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

void FinishTrajectory(TrajectoryOutput& trajectory) {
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

void FinishGeometry(GeometryMapOutput& geometry) {
  geometry.Finish();
  const auto s = geometry.GetStats();
  LOG(INFO) << std::setprecision(9)
            << "livo_atlas geometry map: observed=" << s.observed
            << " submitted=" << s.submitted << " coalesced=" << s.coalesced
            << " delivered=" << s.delivered
            << " resource_limited=" << s.resource_limited
            << " failed=" << s.failed << " revision=" << s.last_revision
            << " pose_version=" << s.last_pose_version
            << " frames=" << s.last_frame_count
            << " optimized_frames=" << s.last_optimized_frame_count
            << " submaps=" << s.last_submap_count
            << " source_voxels=" << s.last_source_voxel_count
            << " points=" << s.last_point_count
            << " peak_work_payloads=" << s.peak_work_payloads
            << " peak_pending=" << s.peak_pending
            << " cache_hits=" << s.geometry.cache_hits
            << " cache_evictions=" << s.geometry.cache_evictions
            << " cache_invalidations=" << s.geometry.cache_invalidations
            << " peak_cached_points=" << s.geometry.peak_cached_points
            << " full_builds=" << s.geometry.geometry.full_builds
            << " cloud_reads=" << s.geometry.geometry.cloud_reads
            << " timestamp_reads=" << s.timestamp_reads
            << " max_observe_seconds=" << s.max_observe_seconds
            << " max_poll_seconds=" << s.max_poll_seconds
            << " max_worker_seconds=" << s.max_worker_seconds
            << " last_latency_seconds=" << s.last_latency_seconds;
}

}  // namespace

LivoNode::LivoNode(std::shared_ptr<RosNode> ros_node, RosNodeOptions options)
    : ros_node_(std::move(ros_node)),
      options_(ValidateNodeOptions(std::move(options))),
      system_(options_.livo.system,
              [this] { events_.Notify(ProcessingEvent::kBackendReady); }),
      dispatcher_(options_.livo.system.sensor_buffer,
                  options_.livo.system.stage_timing,
                  ros_detail::MakeMeasurementCallback(system_),
                  [this] { events_.Notify(ProcessingEvent::kSensorReady); }),
      gaussian_(*ros_node_, system_, options_.livo) {
  const auto& config = options_.livo;
  if (config.global_output.trajectory.enabled) {
    trajectory_publisher_ =
        std::make_unique<ros_integration::KeyframeTrajectoryPublisher>(
            *ros_node_, config.global_output.map_frame);
    trajectory_ = std::make_unique<TrajectoryOutput>(
        system_, config.global_output.trajectory,
        [publisher = trajectory_publisher_.get()](const auto& snapshot) {
          publisher->Publish(snapshot);
        });
  }
  if (config.global_output.geometry.enabled) {
    geometry_publisher_ =
        std::make_unique<ros_integration::GeometryMapPublisher>(
            *ros_node_, config.global_output.map_frame);
    geometry_ = std::make_unique<GeometryMapOutput>(
        system_, config.global_output.geometry, config.system.geometry,
        [publisher = geometry_publisher_.get()](const auto& snapshot) {
          publisher->Publish(snapshot);
        });
  }
  if (trajectory_ || geometry_ || config.gaussian.enabled) {
    system_.SetOnlineSubmapDeltaCallback(
        [this](const auto& update) { ObserveSubmapDelta(update); });
  }
  ros_adapter_.emplace(*ros_node_, options_, dispatcher_);
}

void LivoNode::Spin(const ShutdownSignal& shutdown_signal) {
  try {
    RunThreads(shutdown_signal);
    dispatcher_.RethrowFailure();
    system_.RethrowFailure();
  } catch (...) {
    const auto error = std::current_exception();
    ros_adapter_->Fail(error);
    system_.RecordFailure(error);
    LogSensorStats();
    throw;
  }
}

bool LivoNode::Finish() {
  try {
    // Withdraw preview output before terminal backend work can block.
    gaussian_.StopPreview();
    ros_detail::DrainSensors(dispatcher_, system_);
  } catch (...) {
    system_.RecordFailure(std::current_exception());
    LogSensorStats();
    throw;
  }
  LogSensorStats();
  system_.Finish();
  LogLoopStats(system_, options_.livo);
  const bool succeeded = gaussian_.Finish(options_.livo.gaussian);
  if (trajectory_) FinishTrajectory(*trajectory_);
  if (geometry_) FinishGeometry(*geometry_);
  return succeeded;
}

void LivoNode::RunThreads(const ShutdownSignal& shutdown_signal) {
  const auto& config = options_.livo;
#if LIVO_ATLAS_ROS_VERSION == 1
  const auto middleware_ok = [] { return ros::ok(); };
#else
  const auto context = ros_node_->get_node_base_interface()->get_context();
  const auto middleware_ok = [&] { return context->is_valid(); };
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
                                     double elapsed) {
    std::optional<MapCorrection> correction;
    if (config.global_output.enabled && result.kind != UpdateKind::kVisual &&
        middleware_ok()) {
      correction = system_.GetMapCorrection();
    }
    ros_adapter_->PublishResult(result, cloud, elapsed, correction);
  };
  if (config.system.propagate_imu) {
    callbacks.on_imu_propagation = [this](const PropagationResult& result) {
      ros_adapter_->PublishImu(result);
    };
  }
  if (trajectory_ || geometry_ || config.gaussian.enabled) {
    // Outputs may have work while sensor synchronization is waiting.
    callbacks.poll_outputs = [this] { PollOutputs(); };
  }

#if LIVO_ATLAS_ROS_VERSION == 1
  ros::Timer imu_propagation_timer;
  if (config.system.propagate_imu) {
    imu_propagation_timer = ros_node_->createTimer(
        ros::Duration(0.004), [this](const ros::TimerEvent&) {
          events_.Notify(ProcessingEvent::kImuPropagationDue);
        });
  }
  ros::AsyncSpinner executor(config.executor_threads);
#else
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::MultiThreadedExecutor executor(
      executor_options, config.executor_threads);
  executor.add_node(ros_node_);
  // Check again after spin starts in case stop was requested as it began.
  auto stop_timer = ros_node_->create_wall_timer(kStopCheckInterval, [&] {
    if (!stop_requested()) return;
    events_.Stop();
    if (!middleware_ok()) return;
    try {
      executor.cancel();
    } catch (...) {
      if (middleware_ok()) ros_adapter_->Fail(std::current_exception());
    }
  });
#endif

  if (stop_requested()) {
    events_.Stop();
    return;
  }
  std::thread processing_thread([&] {
    try {
      RunProcessing(dispatcher_, system_, events_, callbacks,
                    kUseSteadyImuClock);
    } catch (...) {
      events_.Stop();
      ros_adapter_->Fail(std::current_exception());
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
  if (trajectory_) trajectory_->ObserveDelta(update);
  if (geometry_) geometry_->ObserveDelta(update);
  gaussian_.ObserveDelta(update);
}

void LivoNode::PollOutputs() {
  if (trajectory_) trajectory_->Poll();
  if (geometry_) geometry_->Poll();
  gaussian_.Poll();
}

void LivoNode::LogSensorStats() const {
  dispatcher_.LogSensorStats(system_.GetSensorBufferCounts(),
                             system_.GetStartupBufferStats());
}

}  // namespace livo_atlas::app
