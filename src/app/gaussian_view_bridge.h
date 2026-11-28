#ifndef LIVO_ATLAS_SRC_APP_GAUSSIAN_VIEW_BRIDGE_H_
#define LIVO_ATLAS_SRC_APP_GAUSSIAN_VIEW_BRIDGE_H_

#include <cstdint>
#include <mutex>
#include <optional>

#if LIVO_ATLAS_ROS_VERSION == 1
#include <livo_atlas/GaussianView.h>
#include <livo_atlas/GaussianViewExpiry.h>
#include <livo_atlas/GaussianViewRequest.h>
#include <ros/publisher.h>
#include <ros/subscriber.h>

namespace ros {
class NodeHandle;
}
#elif LIVO_ATLAS_ROS_VERSION == 2
#include <livo_atlas/msg/gaussian_view.hpp>
#include <livo_atlas/msg/gaussian_view_expiry.hpp>
#include <livo_atlas/msg/gaussian_view_request.hpp>
#include <rclcpp/node.hpp>
#endif

#include "livo_atlas/gaussian/gaussian_free_camera.h"

namespace livo_atlas::app {

// Middleware callbacks own only the newest request. The mapping owner takes
// requests and publishes results from its regular polling context.
class GaussianViewBridge {
#if LIVO_ATLAS_ROS_VERSION == 1
  using Node = ::ros::NodeHandle;
  using RequestMessage = GaussianViewRequest;
  using ResultMessage = GaussianView;
  using ExpiryMessage = GaussianViewExpiry;
#elif LIVO_ATLAS_ROS_VERSION == 2
  using Node = rclcpp::Node;
  using RequestMessage = msg::GaussianViewRequest;
  using ResultMessage = msg::GaussianView;
  using ExpiryMessage = msg::GaussianViewExpiry;
#endif

 public:
  explicit GaussianViewBridge(Node& node);

  std::optional<GaussianFreeCameraRequest> TakeRequest();
  void Publish(const GaussianFreeCameraResult& result);
  void PublishExpiry(const GaussianFreeCameraExpiry& expiry);

 private:
  void Receive(const RequestMessage& message);

  std::mutex mutex_;
  std::optional<GaussianFreeCameraRequest> pending_;
  std::uint64_t last_request_id_ = 0;
  std::uint64_t last_published_id_ = 0;
#if LIVO_ATLAS_ROS_VERSION == 1
  ros::Publisher publisher_;
  ros::Publisher expiry_publisher_;
  ros::Subscriber subscription_;
#elif LIVO_ATLAS_ROS_VERSION == 2
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<ResultMessage>::SharedPtr publisher_;
  rclcpp::Publisher<ExpiryMessage>::SharedPtr expiry_publisher_;
  rclcpp::Subscription<RequestMessage>::SharedPtr subscription_;
#endif
};

}  // namespace livo_atlas::app

#endif  // LIVO_ATLAS_SRC_APP_GAUSSIAN_VIEW_BRIDGE_H_
