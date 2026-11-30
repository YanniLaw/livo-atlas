#include "app/livo_app.h"

#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <iomanip>
#include <memory>
#include <optional>
#include <thread>
#include <utility>

#include "app/gaussian_mapping.h"
#include "app/shutdown_signal.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/core/geometry_map_output.h"
#include "livo_atlas/core/livo_config.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/core/trajectory_output.h"
#include "livo_atlas/ros_common/sensor_dispatcher.h"
#include "ros_common/processing.h"
#if LIVO_ATLAS_ROS_VERSION == 1
#include <ros/spinner.h>

#include "livo_atlas/ros1/geometry_map_publisher.h"
#include "livo_atlas/ros1/keyframe_trajectory_publisher.h"
#include "livo_atlas/ros1/livo_node.h"
namespace ros_integration = livo_atlas::ros1;
#elif LIVO_ATLAS_ROS_VERSION == 2
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include "livo_atlas/ros2/geometry_map_publisher.h"
#include "livo_atlas/ros2/keyframe_trajectory_publisher.h"
#include "livo_atlas/ros2/livo_node.h"
namespace ros_integration = livo_atlas::ros2;
#else
#error "The mapping node requires ROS1 or ROS2"
#endif

namespace livo_atlas::app {
namespace {

using ros_detail::ProcessingCallbacks;
using ros_detail::ProcessingEvent;
using ros_detail::ProcessingEvents;
using ros_detail::RunProcessing;
using ros_detail::SensorDispatcher;

constexpr auto kStopCheckInterval = std::chrono::milliseconds(5);
constexpr bool kUseSteadyImuClock = LIVO_ATLAS_ROS_VERSION == 2;

void RunMappingNode(const std::shared_ptr<RosNode>& node,
                    const LivoConfig& config, const ShutdownSignal& signal,
                    SensorDispatcher& dispatcher, LivoSystem& system,
                    ros_integration::LivoNode& livo_node,
                    ProcessingEvents& events,
                    std::function<void()> poll_outputs) {
#if LIVO_ATLAS_ROS_VERSION == 1
  const auto middleware_ok = [] { return ros::ok(); };
#else
  const auto context = node->get_node_base_interface()->get_context();
  const auto middleware_ok = [&] { return context->is_valid(); };
#endif
  std::atomic<bool> processing_failed{false};
  const auto stop_requested = [&] {
    return signal.requested() || !middleware_ok() ||
           processing_failed.load(std::memory_order_relaxed);
  };
  if (stop_requested()) {
    events.Stop();
    return;
  }

  ProcessingCallbacks callbacks;
  callbacks.on_frontend_result = [&](const FrontendResult& result,
                                     const ColoredCloud::ConstPtr& cloud,
                                     double elapsed) {
    std::optional<MapCorrection> correction;
    if (config.global_output.enabled && result.kind != UpdateKind::kVisual &&
        middleware_ok()) {
      correction = system.GetMapCorrection();
    }
    livo_node.PublishResult(result, cloud, elapsed, correction);
  };
  if (config.system.propagate_imu) {
    callbacks.on_imu_propagation = [&](const PropagationResult& result) {
      livo_node.PublishImu(result);
    };
  }
  callbacks.poll_outputs = std::move(poll_outputs);

#if LIVO_ATLAS_ROS_VERSION == 1
  ros::Timer imu_propagation_timer;
  if (config.system.propagate_imu) {
    imu_propagation_timer = node->createTimer(
        ros::Duration(0.004),
        [&](const ros::TimerEvent&) {
          events.Notify(ProcessingEvent::kImuPropagationDue);
        });
  }
  ros::AsyncSpinner executor(config.executor_threads);
#else
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::MultiThreadedExecutor executor(
      executor_options, config.executor_threads);
  executor.add_node(node);
  // Check again after spin starts in case stop was requested as it began.
  auto stop_timer = node->create_wall_timer(kStopCheckInterval, [&] {
    if (!stop_requested()) return;
    events.Stop();
    if (!middleware_ok()) return;
    try {
      executor.cancel();
    } catch (...) {
      if (middleware_ok()) livo_node.Fail(std::current_exception());
    }
  });
#endif

  if (stop_requested()) {
    events.Stop();
    return;
  }
  std::thread processing_thread([&] {
    try {
      RunProcessing(dispatcher, system, events, callbacks, kUseSteadyImuClock);
    } catch (...) {
      events.Stop();
      livo_node.Fail(std::current_exception());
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
    events.Stop();
    executor.stop();
#else
    if (!stop_requested()) executor.spin();
    events.Stop();
#endif
  } catch (...) {
    events.Stop();
    processing_thread.join();
    throw;
  }
  processing_thread.join();
}

}  // namespace

int RunLivo(int argc, char** argv) {
  int exit_code = 0;
  // Keep ownership through catch reporting and the final middleware shutdown.
  std::optional<ShutdownSignal> shutdown_signal;
  try {
#if LIVO_ATLAS_ROS_VERSION == 1
    // NodeHandle can wait for the master. Preserve ROS1's interruptible startup
    // until the node exists and the application can service its own stop flag.
    ros::init(argc, argv, "laserMapping");
    auto node = std::make_shared<ros::NodeHandle>();
    shutdown_signal.emplace();
#else
    shutdown_signal.emplace();
    rclcpp::init(argc, argv, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<rclcpp::Node>("laserMapping");
#endif
    const auto parameters = ros_integration::ReadNodeOptions(*node);
    GaussianMapping::ValidateConfig(parameters.livo);
    ProcessingEvents events;
    LivoSystem system(parameters.livo.system,
                      [&] { events.Notify(ProcessingEvent::kBackendReady); });
    SensorDispatcher dispatcher(
        parameters.livo.system.sensor_buffer,
        parameters.livo.system.stage_timing,
        ros_detail::MakeMeasurementCallback(system),
        [&] { events.Notify(ProcessingEvent::kSensorReady); });
    std::function<void()> poll_background_outputs;
    GaussianMapping gaussian(*node, system, parameters.livo);
    // The worker joins before its captured publisher handles are destroyed.
    std::unique_ptr<ros_integration::KeyframeTrajectoryPublisher>
        trajectory_publisher;
    std::unique_ptr<TrajectoryOutput> trajectory;
    if (parameters.livo.global_output.trajectory.enabled) {
      trajectory_publisher =
          std::make_unique<ros_integration::KeyframeTrajectoryPublisher>(
              *node, parameters.livo.global_output.map_frame);
      trajectory = std::make_unique<TrajectoryOutput>(
          system, parameters.livo.global_output.trajectory,
          [publisher = trajectory_publisher.get()](const auto& snapshot) {
            publisher->Publish(snapshot);
          });
    }
    std::unique_ptr<ros_integration::GeometryMapPublisher> geometry_publisher;
    std::unique_ptr<GeometryMapOutput> geometry;
    if (parameters.livo.global_output.geometry.enabled) {
      geometry_publisher =
          std::make_unique<ros_integration::GeometryMapPublisher>(
              *node, parameters.livo.global_output.map_frame);
      geometry = std::make_unique<GeometryMapOutput>(
          system, parameters.livo.global_output.geometry,
          parameters.livo.system.geometry,
          [publisher = geometry_publisher.get()](const auto& snapshot) {
            publisher->Publish(snapshot);
          });
    }
    if (trajectory || geometry || parameters.livo.gaussian.enabled) {
      system.SetOnlineSubmapDeltaCallback([&](const auto& update) {
        if (trajectory) trajectory->ObserveDelta(update);
        if (geometry) geometry->ObserveDelta(update);
        gaussian.ObserveDelta(update);
      });
      // Outputs can have pending work while sensor synchronization is waiting.
      poll_background_outputs = [&] {
        if (trajectory) trajectory->Poll();
        if (geometry) geometry->Poll();
        gaussian.Poll();
      };
    }
    ros_integration::LivoNode livo_node(*node, parameters, dispatcher);
    const auto log_sensor_stats = [&] {
      dispatcher.LogSensorStats(system.GetSensorBufferCounts(),
                                system.GetStartupBufferStats());
    };
    bool finishing = false;
    try {
      RunMappingNode(node, parameters.livo, *shutdown_signal, dispatcher,
                     system, livo_node, events,
                     std::move(poll_background_outputs));
      dispatcher.RethrowFailure();
      system.RethrowFailure();
      finishing = true;
      // Withdraw preview output before terminal backend work can block.
      gaussian.StopPreview();
      ros_detail::DrainSensors(dispatcher, system);
    } catch (...) {
      const auto error = std::current_exception();
      if (!finishing) livo_node.Fail(error);
      system.RecordFailure(error);
      log_sensor_stats();
      throw;
    }
    log_sensor_stats();
    system.Finish();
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
      if (!parameters.livo.system.loop_closure->pose_graph_enabled) {
        LOG(INFO) << "livo_atlas loop detection: detected=" << s.detected;
      }
    }
    if (!gaussian.Finish(parameters.livo.gaussian)) exit_code = 1;
    if (trajectory) {
      trajectory->Finish();
      const auto s = trajectory->GetStats();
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
    if (geometry) {
      geometry->Finish();
      const auto s = geometry->GetStats();
      // Delivery means the consumer returned; ROS may already be shut down.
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
  } catch (const std::exception& error) {
    LOG(ERROR) << "LIVO initialization or processing failed: " << error.what();
    exit_code = 1;
  } catch (...) {
    LOG(ERROR) << "LIVO initialization or processing failed: unknown exception";
    exit_code = 1;
  }
#if LIVO_ATLAS_ROS_VERSION == 1
  ros::shutdown();
#else
  rclcpp::shutdown();
#endif
  return exit_code;
}

}  // namespace livo_atlas::app
