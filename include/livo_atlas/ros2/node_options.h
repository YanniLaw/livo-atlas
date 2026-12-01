#ifndef LIVO_ATLAS_ROS2_NODE_OPTIONS_H_
#define LIVO_ATLAS_ROS2_NODE_OPTIONS_H_

#include <rclcpp/rclcpp.hpp>

#include "livo_atlas/core/livo_config.h"

namespace livo_atlas::ros2 {

struct NodeOptions {
  LivoConfig livo;
};

NodeOptions ReadNodeOptions(rclcpp::Node& node);

}  // namespace livo_atlas::ros2
#endif  // LIVO_ATLAS_ROS2_NODE_OPTIONS_H_
