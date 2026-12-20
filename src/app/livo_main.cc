#include <exception>
#include <memory>
#include <optional>

#include "livo_atlas/app/livo_node.h"
#include "livo_atlas/app/shutdown_signal.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/timing.h"

#if LIVO_ATLAS_ROS_VERSION == 1
#include <ros/init.h>
#include <ros/node_handle.h>

#include "livo_atlas/ros1/livo_config.h"
#else
#include <cstdlib>
#include <rclcpp/node.hpp>
#include <rclcpp/utilities.hpp>

#include "livo_atlas/ros2/livo_config.h"
#endif

namespace app = livo_atlas::app;

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  int exit_code = 1;
  // Keep ownership through catch reporting and the final middleware shutdown.
  std::optional<app::ShutdownSignal> shutdown_signal;
  try {
#if LIVO_ATLAS_ROS_VERSION == 1
    // NodeHandle can wait for the master. Preserve ROS1's interruptible startup
    // until the node exists and the application can service its own stop flag.
    ros::init(argc, argv, "laserMapping");
    const auto ros_node = std::make_shared<ros::NodeHandle>();
    shutdown_signal.emplace();
#else
    shutdown_signal.emplace();
    // Direct execution from the build tree bypasses the workspace hook.
    setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp", 0);
    rclcpp::init(argc, argv, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
    const auto ros_node = std::make_shared<rclcpp::Node>("laserMapping");
#endif
    app::LivoNode node(ros_node,
                       app::ros_integration::ReadLivoConfig(*ros_node));
    node.Spin(*shutdown_signal);
    exit_code = node.Finish() ? 0 : 1;
  } catch (const std::exception& error) {
    LOG(ERROR) << "LIVO initialization or processing failed: " << error.what();
  } catch (...) {
    LOG(ERROR) << "LIVO initialization or processing failed: unknown exception";
  }
  // The node and its producers have stopped, including after an exception.
  livo_atlas::FlushStageTimings();
#if LIVO_ATLAS_ROS_VERSION == 1
  ros::shutdown();
#else
  rclcpp::shutdown();
#endif
  return exit_code;
}
