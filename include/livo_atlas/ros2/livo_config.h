#ifndef LIVO_ATLAS_ROS2_LIVO_CONFIG_H_
#define LIVO_ATLAS_ROS2_LIVO_CONFIG_H_

#include <rclcpp/rclcpp.hpp>

#include "livo_atlas/core/livo_config.h"

namespace livo_atlas::ros2 {

LivoConfig ReadLivoConfig(rclcpp::Node& node);

}  // namespace livo_atlas::ros2
#endif  // LIVO_ATLAS_ROS2_LIVO_CONFIG_H_
