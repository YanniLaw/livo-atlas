#ifndef LIVO_ATLAS_ROS1_SUBMAP_PUBLISHER_H_
#define LIVO_ATLAS_ROS1_SUBMAP_PUBLISHER_H_

#include <livo_atlas/SubmapQuery.h>
#include <ros/publisher.h>
#include <ros/service_server.h>

#include <memory>
#include <string>

#include "livo_atlas/ros_common/submap_queries.h"

namespace ros {
class NodeHandle;
}

namespace livo_atlas::ros1 {

class SubmapPublisher {
 public:
  SubmapPublisher(ros::NodeHandle& node, GeometryOptions geometry,
                  std::string map_frame);
  void Publish(std::shared_ptr<const MapView> view);

 private:
  bool Query(SubmapQuery::Request& request, SubmapQuery::Response& response);

  const std::string map_frame_;
  ros_detail::SubmapQueries queries_;
  ros::Publisher catalog_;
  ros::ServiceServer service_;
};

}  // namespace livo_atlas::ros1

#endif  // LIVO_ATLAS_ROS1_SUBMAP_PUBLISHER_H_
