#ifndef LIVO_ATLAS_ROS_COMMON_SUBMAP_MESSAGES_H_
#define LIVO_ATLAS_ROS_COMMON_SUBMAP_MESSAGES_H_

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <string>

#include "livo_atlas/core/map_view.h"
#include "livo_atlas/ros_common/geometry_messages.h"
#include "livo_atlas/ros_common/submap_queries.h"

namespace livo_atlas::ros_detail {

template <typename Entry>
void SetSubmapEntry(const OnlineSubmap& submap,
                    const RigidTransform& parent_from_submap, Entry& entry) {
  entry.id = submap.primary.id;
  entry.membership_revision = submap.membership_revision;
  entry.anchor_keyframe_id = submap.primary.anchor_keyframe_id;
  entry.primary_count = submap.primary.keyframe_ids.size();
  entry.state = static_cast<std::uint8_t>(submap.state);
  auto& transform = entry.parent_from_submap;
  const auto& translation = parent_from_submap.translation;
  transform.translation.x = translation.x();
  transform.translation.y = translation.y();
  transform.translation.z = translation.z();
  const auto rotation =
      Eigen::Quaterniond(parent_from_submap.rotation).normalized();
  transform.rotation.x = rotation.x();
  transform.rotation.y = rotation.y();
  transform.rotation.z = rotation.z();
  transform.rotation.w = rotation.w();
}

template <typename Catalog, typename Stamp>
Catalog MakeSubmapCatalog(const MapView& view, const std::string& producer_id,
                          std::uint64_t view_id, const std::string& map_frame,
                          const Stamp& stamp) {
  Catalog catalog;
  catalog.header.stamp = stamp;
  catalog.header.frame_id =
      view.poses->parent_frame == PoseFrame::kOdom ? "camera_init" : map_frame;
  catalog.producer_id = producer_id;
  catalog.view_id = view_id;
  catalog.pose_version = view.poses->version;
  catalog.frame_count = view.poses->frame_count;
  catalog.submaps.resize(view.submaps.size());
  for (std::size_t i = 0; i < view.submaps.size(); ++i) {
    const auto& submap = view.submaps[i];
    const auto& anchor = view.poses->poses[submap.primary.anchor_keyframe_id];
    SetSubmapEntry(submap, anchor.parent_from_body(), catalog.submaps[i]);
  }
  return catalog;
}

template <typename Request, typename Response, typename Stamp>
void SetSubmapResponse(const Request& request, const SubmapQueryResult& result,
                       const std::string& map_frame, Stamp stamp,
                       Response& response) {
  response.producer_id = request.producer_id;
  response.view_id = request.view_id;
  response.submap_id = request.submap_id;
  response.status = static_cast<std::uint8_t>(result.status);
  response.message = result.message;
  if (!result.cloud) return;

  const auto& source = *result.cloud;
  response.pose_version = source.frontier.version;
  response.frame_count = source.frontier.frame_count;
  response.parent_frame = source.frontier.parent_frame == PoseFrame::kOdom
                              ? "camera_init"
                              : map_frame;
  SetSubmapEntry(source.membership, source.parent_from_submap, response.submap);
  auto& cloud = response.cloud;
  cloud.header.stamp = stamp(source.stamp_ns);
  cloud.header.frame_id = "submap_" + std::to_string(request.submap_id);
  SetXyziLayout(cloud);
  cloud.width = source.point_count;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.data = source.bytes;
}

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_SUBMAP_MESSAGES_H_
