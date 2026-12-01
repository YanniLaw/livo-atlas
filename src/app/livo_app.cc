#include "livo_atlas/app/livo_app.h"

#include <exception>
#include <memory>
#include <optional>

#include "livo_atlas/app/livo_node.h"
#include "livo_atlas/app/shutdown_signal.h"
#include "livo_atlas/common/logging.h"

namespace livo_atlas::app {

int RunLivo(int argc, char** argv) {
  int exit_code = 1;
  // Keep ownership through catch reporting and the final middleware shutdown.
  std::optional<ShutdownSignal> shutdown_signal;
  try {
#if LIVO_ATLAS_ROS_VERSION == 1
    // NodeHandle can wait for the master. Preserve ROS1's interruptible startup
    // until the node exists and the application can service its own stop flag.
    ros::init(argc, argv, "laserMapping");
    const auto ros_node = std::make_shared<ros::NodeHandle>();
    shutdown_signal.emplace();
#else
    shutdown_signal.emplace();
    rclcpp::init(argc, argv, rclcpp::InitOptions(),
                 rclcpp::SignalHandlerOptions::None);
    const auto ros_node = std::make_shared<rclcpp::Node>("laserMapping");
#endif
    LivoNode livo_node(ros_node, ros_integration::ReadNodeOptions(*ros_node));
    livo_node.Spin(*shutdown_signal);
    exit_code = livo_node.Finish() ? 0 : 1;
  } catch (const std::exception& error) {
    LOG(ERROR) << "LIVO initialization or processing failed: " << error.what();
  } catch (...) {
    LOG(ERROR) << "LIVO initialization or processing failed: unknown exception";
  }
#if LIVO_ATLAS_ROS_VERSION == 1
  ros::shutdown();
#else
  rclcpp::shutdown();
#endif
  return exit_code;
}

}  // namespace livo_atlas::app
