#include "livo_atlas/ros2/submap_publisher.h"

#include <cstdint>
#include <rclcpp/qos.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <utility>

#include "livo_atlas/ros_common/submap_messages.h"

namespace livo_atlas::ros2 {

SubmapPublisher::SubmapPublisher(rclcpp::Node& node, GeometryOptions geometry,
                                 std::string map_frame)
    : map_frame_(std::move(map_frame)),
      clock_(node.get_clock()),
      context_(node.get_node_base_interface()->get_context()),
      queries_(ros_detail::MakeSubmapRead(geometry)) {
  catalog_ = node.create_publisher<msg::SubmapList>(
      "submap_list", rclcpp::QoS(1).reliable().transient_local());
  service_ = node.create_service<srv::SubmapQuery>(
      "submap_query", [this](const srv::SubmapQuery::Request::SharedPtr request,
                             srv::SubmapQuery::Response::SharedPtr response) {
        const auto result = queries_.Request(
            request->producer_id, request->view_id, request->submap_id);
        ros_detail::SetSubmapResponse(
            *request, result, map_frame_,
            [](std::int64_t ns) { return rclcpp::Time(ns, RCL_ROS_TIME); },
            *response);
      });
}

void SubmapPublisher::Publish(std::shared_ptr<const MapView> view) {
  if (!rclcpp::ok(context_)) return;
  const auto stamp = clock_->now();
  const auto view_id = queries_.AddView(view, stamp.nanoseconds());
  catalog_->publish(ros_detail::MakeSubmapCatalog<msg::SubmapList>(
      *view, queries_.producer_id(), view_id, map_frame_, stamp));
}

}  // namespace livo_atlas::ros2
