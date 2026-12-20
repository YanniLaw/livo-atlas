#include <gtest/gtest.h>

#include <cstdlib>
#include <rclcpp/rclcpp.hpp>

#include "livo_atlas/common/logging.h"

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  // Keep simulated clocks and sensor data local to the test host.
  unsetenv("ROS_LOCALHOST_ONLY");
  setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  setenv("ROS_DOMAIN_ID", "97", 0);
  setenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp", 0);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
