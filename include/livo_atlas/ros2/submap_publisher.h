#ifndef LIVO_ATLAS_ROS2_SUBMAP_PUBLISHER_H_
#define LIVO_ATLAS_ROS2_SUBMAP_PUBLISHER_H_

#include <livo_atlas/msg/submap_list.hpp>
#include <livo_atlas/srv/submap_query.hpp>
#include <memory>
#include <rclcpp/clock.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/service.hpp>
#include <string>

#include "livo_atlas/ros_common/submap_queries.h"

namespace livo_atlas::ros2 {

class SubmapPublisher {
 public:
  SubmapPublisher(rclcpp::Node& node, GeometryOptions geometry,
                  std::string map_frame);
  void Publish(std::shared_ptr<const MapView> view);

 private:
  const std::string map_frame_;
  const rclcpp::Clock::SharedPtr clock_;
  const rclcpp::Context::SharedPtr context_;
  ros_detail::SubmapQueries queries_;
  rclcpp::Publisher<msg::SubmapList>::SharedPtr catalog_;
  rclcpp::Service<srv::SubmapQuery>::SharedPtr service_;
};

}  // namespace livo_atlas::ros2

#endif  // LIVO_ATLAS_ROS2_SUBMAP_PUBLISHER_H_
