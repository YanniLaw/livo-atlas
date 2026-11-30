#ifndef LIVO_ATLAS_ROS2_LIVO_NODE_H_
#define LIVO_ATLAS_ROS2_LIVO_NODE_H_

#include <chrono>
#include <exception>
#include <optional>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros2/livo_publisher.h"
#include "livo_atlas/ros2/node_options.h"
#include "livo_atlas/ros_common/sensor_dispatcher.h"

namespace livo_atlas::ros2 {

class LivoNode {
 public:
  LivoNode(rclcpp::Node& node, const NodeOptions& parameters,
           ros_detail::SensorDispatcher& dispatcher);
  ~LivoNode();
  LivoNode(const LivoNode&) = delete;
  LivoNode& operator=(const LivoNode&) = delete;

  void PublishResult(const FrontendResult& result,
                     const ColoredCloud::ConstPtr& colored_cloud,
                     double elapsed,
                     const std::optional<MapCorrection>& correction);
  void PublishImu(const PropagationResult& result);
  void Fail(std::exception_ptr error);

 private:
  LivoPublisher publisher_;
  rclcpp::Context::SharedPtr context_;
  ros_detail::SensorDispatcher& dispatcher_;
  const bool stage_timing_;
  std::chrono::steady_clock::time_point last_propagation_;
  // Destroy callback sources before the state they access.
  rclcpp::CallbackGroup::SharedPtr lidar_group_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::CallbackGroup::SharedPtr image_group_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr livox_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_;
};

}  // namespace livo_atlas::ros2

#endif  // LIVO_ATLAS_ROS2_LIVO_NODE_H_
