#ifndef LIVO_ATLAS_ROS1_LIVO_NODE_H_
#define LIVO_ATLAS_ROS1_LIVO_NODE_H_

#include <chrono>
#include <exception>
#include <optional>

#include <image_transport/image_transport.h>
#include <ros/ros.h>

#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros1/livo_publisher.h"
#include "livo_atlas/ros1/node_options.h"
#include "livo_atlas/ros_common/sensor_dispatcher.h"

namespace livo_atlas::ros1 {

class LivoNode {
 public:
  LivoNode(ros::NodeHandle& node, const NodeOptions& parameters,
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
  image_transport::ImageTransport transport_;
  LivoPublisher publisher_;
  ros_detail::SensorDispatcher& dispatcher_;
  const bool stage_timing_;
  std::chrono::steady_clock::time_point last_propagation_;
  // Destroy callback sources before the state they access.
  ros::Subscriber lidar_, imu_, image_;
};

}  // namespace livo_atlas::ros1

#endif  // LIVO_ATLAS_ROS1_LIVO_NODE_H_
