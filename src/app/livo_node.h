#ifndef LIVO_ATLAS_APP_LIVO_NODE_H_
#define LIVO_ATLAS_APP_LIVO_NODE_H_

#include <memory>
#include <optional>

#include "app/gaussian_mapping.h"
#include "livo_atlas/core/geometry_map_output.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/core/trajectory_output.h"
#include "livo_atlas/ros_common/sensor_dispatcher.h"
#include "ros_common/processing.h"

#if LIVO_ATLAS_ROS_VERSION == 1
#include "livo_atlas/ros1/geometry_map_publisher.h"
#include "livo_atlas/ros1/keyframe_trajectory_publisher.h"
#include "livo_atlas/ros1/livo_node.h"
#include "livo_atlas/ros1/node_options.h"
#elif LIVO_ATLAS_ROS_VERSION == 2
#include "livo_atlas/ros2/geometry_map_publisher.h"
#include "livo_atlas/ros2/keyframe_trajectory_publisher.h"
#include "livo_atlas/ros2/livo_node.h"
#include "livo_atlas/ros2/node_options.h"
#else
#error "The mapping node requires ROS1 or ROS2"
#endif

namespace livo_atlas::app {

#if LIVO_ATLAS_ROS_VERSION == 1
namespace ros_integration = ros1;
#else
namespace ros_integration = ros2;
#endif

using RosNodeOptions = ros_integration::NodeOptions;

class ShutdownSignal;

// Owns one online SLAM run on the supplied ROS node.
class LivoNode {
 public:
  LivoNode(std::shared_ptr<RosNode> ros_node, RosNodeOptions options);
  LivoNode(const LivoNode&) = delete;
  LivoNode& operator=(const LivoNode&) = delete;

  void Spin(const ShutdownSignal& shutdown_signal);

  // After Spin() succeeds, finish on the calling thread.
  bool Finish();

 private:
  void RunThreads(const ShutdownSignal& shutdown_signal);
  void ObserveSubmapDelta(const OnlineSubmapDelta& update);
  void PollOutputs();
  void LogSensorStats() const;

  const std::shared_ptr<RosNode> ros_node_;
  const RosNodeOptions options_;
  // The event state outlives the pose graph's readiness callback.
  ros_detail::ProcessingEvents events_;
  LivoSystem system_;
  ros_detail::SensorDispatcher dispatcher_;
  GaussianMapping gaussian_;
  std::unique_ptr<ros_integration::KeyframeTrajectoryPublisher>
      trajectory_publisher_;
  std::unique_ptr<TrajectoryOutput> trajectory_;
  std::unique_ptr<ros_integration::GeometryMapPublisher> geometry_publisher_;
  std::unique_ptr<GeometryMapOutput> geometry_;
  // Start after output setup and release before the dispatcher.
  std::optional<ros_integration::LivoNode> ros_adapter_;
};

}  // namespace livo_atlas::app

#endif  // LIVO_ATLAS_APP_LIVO_NODE_H_
