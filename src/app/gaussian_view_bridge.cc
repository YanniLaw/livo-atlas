#include "livo_atlas/app/gaussian_view_bridge.h"

#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <utility>

#if LIVO_ATLAS_ROS_VERSION == 1
#include <ros/node_handle.h>
#include <ros/time.h>
#elif LIVO_ATLAS_ROS_VERSION == 2
#include <rclcpp/qos.hpp>
#endif

namespace livo_atlas::app {

GaussianViewBridge::GaussianViewBridge(Node& node) {
#if LIVO_ATLAS_ROS_VERSION == 1
  publisher_ = node.advertise<ResultMessage>("gaussian_view", 1);
  expiry_publisher_ = node.advertise<ExpiryMessage>("gaussian_view/expired", 1);
  subscription_ = node.subscribe<RequestMessage, const RequestMessage::ConstPtr&>(
      "gaussian_view/request", 1,
      [this](const RequestMessage::ConstPtr& message) { Receive(*message); });
#elif LIVO_ATLAS_ROS_VERSION == 2
  clock_ = node.get_clock();
  const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
  publisher_ = node.create_publisher<ResultMessage>("gaussian_view", qos);
  expiry_publisher_ =
      node.create_publisher<ExpiryMessage>("gaussian_view/expired", qos);
  subscription_ = node.create_subscription<RequestMessage>(
      "gaussian_view/request", qos,
      [this](RequestMessage::ConstSharedPtr message) { Receive(*message); });
#endif
}

void GaussianViewBridge::Receive(const RequestMessage& message) {
  constexpr auto kMaxDimension =
      static_cast<std::uint64_t>(std::numeric_limits<int>::max());
  if ((message.parent_frame != "map" && message.parent_frame != "odom") ||
      message.width > kMaxDimension || message.height > kMaxDimension)
    return;

  // ROS poses place the optical camera in the parent. The renderer projects
  // from the parent into the optical camera.
  const auto& pose = message.parent_from_camera;
  const Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x,
                                       pose.orientation.y, pose.orientation.z);
  if (!orientation.coeffs().allFinite() ||
      std::abs(orientation.squaredNorm() - 1) > 1e-6)
    return;
  const Eigen::Vector3d translation(pose.position.x, pose.position.y,
                                    pose.position.z);

  GaussianFreeCameraRequest request;
  request.request_id = message.request_id;
  request.parent_frame =
      message.parent_frame == "map" ? PoseFrame::kMap : PoseFrame::kOdom;
  request.width = static_cast<int>(message.width);
  request.height = static_cast<int>(message.height);
  for (int row = 0; row < 3; ++row)
    for (int column = 0; column < 3; ++column)
      request.K(row, column) = message.k[3 * row + column];
  request.camera_from_parent.rotation =
      orientation.normalized().toRotationMatrix().transpose();
  request.camera_from_parent.translation =
      -request.camera_from_parent.rotation * translation;
  if (!IsValidGaussianFreeCameraRequest(request)) return;

  std::lock_guard<std::mutex> lock(mutex_);
  if (request.request_id <= last_request_id_) return;
  last_request_id_ = request.request_id;
  pending_ = std::move(request);
}

std::optional<GaussianFreeCameraRequest> GaussianViewBridge::TakeRequest() {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(pending_, std::nullopt);
}

void GaussianViewBridge::Publish(const GaussianFreeCameraResult& result) {
  const auto& camera = result.camera;
  if (camera.request_id <= last_published_id_) return;

  ResultMessage message;
  message.request_id = camera.request_id;
  message.map_sequence = result.map_sequence;
  message.pose_version = result.pose_version;
  message.parent_frame = camera.parent_frame == PoseFrame::kMap ? "map" : "odom";
  message.width = camera.width;
  message.height = camera.height;
  message.submap_ids = result.selected_ids;
  message.gaussian_count = result.gaussian_count;
  message.covered_pixels = result.covered_pixels;
  message.selection_seconds = result.selection_seconds;
  message.render_seconds = result.render_seconds;
  message.worker_seconds = result.worker_seconds;
  message.latency_seconds = result.latency_seconds;
  message.gpu_peak_allocated_bytes = result.gpu_peak_allocated_bytes;
  auto& image = message.image;
  image.header.frame_id = "gaussian_view_optical";
  if (!result.rgb.empty()) {
    image.width = message.width;
    image.height = message.height;
    image.encoding = "rgb8";
    image.step = 3 * message.width;
    image.data = result.rgb;
  }
#if LIVO_ATLAS_ROS_VERSION == 1
  image.header.stamp = ros::Time::now();
  publisher_.publish(message);
#elif LIVO_ATLAS_ROS_VERSION == 2
  image.header.stamp = clock_->now();
  publisher_->publish(message);
#endif
  last_published_id_ = camera.request_id;
}

void GaussianViewBridge::PublishExpiry(const GaussianFreeCameraExpiry& expiry) {
  ExpiryMessage message;
  message.request_id = expiry.request_id;
  message.pose_version = expiry.pose_version;
#if LIVO_ATLAS_ROS_VERSION == 1
  expiry_publisher_.publish(message);
#elif LIVO_ATLAS_ROS_VERSION == 2
  expiry_publisher_->publish(message);
#endif
}

}  // namespace livo_atlas::app
