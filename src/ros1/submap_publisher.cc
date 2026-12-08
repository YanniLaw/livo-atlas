#include "livo_atlas/ros1/submap_publisher.h"

#include <livo_atlas/SubmapList.h>
#include <ros/ros.h>

#include <cstdint>
#include <utility>

#include "livo_atlas/ros_common/submap_messages.h"

namespace livo_atlas::ros1 {

SubmapPublisher::SubmapPublisher(ros::NodeHandle& node,
                                 GeometryOptions geometry,
                                 std::string map_frame)
    : map_frame_(std::move(map_frame)),
      queries_(ros_detail::MakeSubmapRead(geometry)),
      catalog_(node.advertise<SubmapList>("submap_list", 1, true)),
      service_(node.advertiseService("submap_query", &SubmapPublisher::Query,
                                     this)) {}

void SubmapPublisher::Publish(std::shared_ptr<const MapView> view) {
  if (!ros::ok()) return;
  const auto stamp = ros::Time::now();
  const auto view_id = queries_.AddView(view, stamp.toNSec());
  catalog_.publish(ros_detail::MakeSubmapCatalog<SubmapList>(
      *view, queries_.producer_id(), view_id, map_frame_, stamp));
}

bool SubmapPublisher::Query(SubmapQuery::Request& request,
                            SubmapQuery::Response& response) {
  const auto result =
      queries_.Request(request.producer_id, request.view_id, request.submap_id);
  ros_detail::SetSubmapResponse(
      request, result, map_frame_,
      [](std::int64_t ns) {
        ros::Time stamp;
        stamp.fromNSec(ns);
        return stamp;
      },
      response);
  return true;
}

}  // namespace livo_atlas::ros1
