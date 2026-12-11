#ifndef LIVO_ATLAS_APP_LIVO_NODE_H_
#define LIVO_ATLAS_APP_LIVO_NODE_H_

#include <chrono>
#include <exception>
#include <memory>
#include <optional>

#include "livo_atlas/app/gaussian_mapping.h"
#include "livo_atlas/core/geometry_map_worker.h"
#include "livo_atlas/core/keyframe_trajectory_worker.h"
#include "livo_atlas/core/livo_config.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros_common/input_diagnostics.h"
#include "livo_atlas/ros_common/processing.h"

#if LIVO_ATLAS_ROS_VERSION == 1
#include <diagnostic_msgs/DiagnosticArray.h>
#include <image_transport/image_transport.h>
#include <ros/publisher.h>
#include <ros/subscriber.h>

#include "livo_atlas/ros1/geometry_map_publisher.h"
#include "livo_atlas/ros1/keyframe_trajectory_publisher.h"
#include "livo_atlas/ros1/livo_publisher.h"
#include "livo_atlas/ros1/submap_publisher.h"
#elif LIVO_ATLAS_ROS_VERSION == 2
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "livo_atlas/ros2/geometry_map_publisher.h"
#include "livo_atlas/ros2/keyframe_trajectory_publisher.h"
#include "livo_atlas/ros2/livo_publisher.h"
#include "livo_atlas/ros2/submap_publisher.h"
#else
#error "The mapping node requires ROS1 or ROS2"
#endif

namespace livo_atlas::ros_test {
struct LivoNodeAccess;
}  // namespace livo_atlas::ros_test

namespace livo_atlas::app {

#if LIVO_ATLAS_ROS_VERSION == 1
namespace ros_integration = ros1;
#else
namespace ros_integration = ros2;
#endif

class ShutdownSignal;

// Owns one online SLAM run on the supplied ROS node.
class LivoNode {
 public:
  LivoNode(std::shared_ptr<RosNode> ros_node, LivoConfig config);
  LivoNode(const LivoNode&) = delete;
  LivoNode& operator=(const LivoNode&) = delete;

  void Spin(const ShutdownSignal& shutdown_signal);

  // After Spin() succeeds, finish on the calling thread.
  bool Finish();

 private:
  friend struct ::livo_atlas::ros_test::LivoNodeAccess;

  void SubscribeSensors();
  void PublishResult(const FrontendResult& result,
                     const ColoredCloud::ConstPtr& colored_cloud,
                     double frontend_seconds,
                     const std::optional<MapCorrection>& correction);
  void PublishImu(const PropagationResult& result);
  void PublishSlamStatus(const SlamStatus& status);
  void Fail(std::exception_ptr error);
  void RunThreads(const ShutdownSignal& shutdown_signal);
  void ObserveSubmapDelta(const OnlineSubmapDelta& update);
  void PollOutputs();
  void LogSensorStats() const;

  const std::shared_ptr<RosNode> ros_node_;
  const LivoConfig config_;
  // The event state outlives the pose graph's readiness callback.
  ros_detail::ProcessingEvents events_;
  LivoSystem system_;
  ros_detail::InputDiagnostics diagnostics_;
  GaussianMapping gaussian_;
  std::unique_ptr<ros_integration::KeyframeTrajectoryPublisher>
      trajectory_publisher_;
  std::unique_ptr<KeyframeTrajectoryWorker> trajectory_worker_;
  std::unique_ptr<ros_integration::GeometryMapPublisher> geometry_publisher_;
  std::unique_ptr<GeometryMapWorker> geometry_map_worker_;
  std::unique_ptr<ros_integration::SubmapPublisher> submap_publisher_;
  std::chrono::steady_clock::time_point next_submap_list_publish_time_ =
      std::chrono::steady_clock::time_point::min();
  std::chrono::steady_clock::time_point next_slam_status_publish_time_ =
      std::chrono::steady_clock::time_point::min();
  bool submap_list_dirty_ = true;
  std::chrono::steady_clock::time_point last_imu_publish_time_;
#if LIVO_ATLAS_ROS_VERSION == 1
  ros::Publisher slam_status_;
  std::optional<image_transport::ImageTransport> transport_;
#else
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      slam_status_;
  rclcpp::Context::SharedPtr context_;
#endif
  std::optional<ros_integration::LivoPublisher> publisher_;

  // Release subscriptions before their callback state.
#if LIVO_ATLAS_ROS_VERSION == 1
  ros::Subscriber lidar_, imu_, image_;
#else
  rclcpp::CallbackGroup::SharedPtr lidar_group_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::CallbackGroup::SharedPtr image_group_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr livox_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_;
#endif
};

}  // namespace livo_atlas::app

#endif  // LIVO_ATLAS_APP_LIVO_NODE_H_
