#ifndef LIVO_ATLAS_ROS2_LIVO_PUBLISHER_H_
#define LIVO_ATLAS_ROS2_LIVO_PUBLISHER_H_

#include <tf2_ros/transform_broadcaster.h>

#include <cstdint>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "livo_atlas/common/filter_state.h"
#include "livo_atlas/core/map_publication_options.h"
#include "livo_atlas/frontend/frontend_result.h"
#include "livo_atlas/frontend/synchronized_measurements.h"
#include "livo_atlas/mapping/map_correction.h"
#include "livo_atlas/sensor/point_types.h"

namespace livo_atlas::ros_detail {
class PublicationTiming;
}  // namespace livo_atlas::ros_detail

namespace livo_atlas::ros2 {

class LivoPublisher {
 public:
  LivoPublisher(rclcpp::Node& node, FrontendMode mode, int image_queue_size = 1,
                MapPublicationOptions map_publication = {},
                bool stage_timing = false);
  // Catch callers passing the former path limit in place of the timing flag.
  LivoPublisher(rclcpp::Node&, FrontendMode, int, MapPublicationOptions,
                int) = delete;
  ~LivoPublisher();
  LivoPublisher(const LivoPublisher&) = delete;
  LivoPublisher& operator=(const LivoPublisher&) = delete;
  void Publish(const FrontendResult& result,
               const ColoredCloud::ConstPtr& colored_cloud,
               const std::optional<MapCorrection>& correction = std::nullopt);
  void PublishImuPropagation(const FilterState& state, double timestamp);

 private:
  void PublishCloud(const FrontendResult& result,
                    const ColoredCloud::ConstPtr& colored_cloud,
                    ros_detail::PublicationTiming& timing);

  rclcpp::Node& node_;
  FrontendMode mode_;
  bool stage_timing_;
  MapPublicationOptions map_publication_;
  std::int64_t last_global_stamp_ns_ = 0;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr global_pose_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_, effect_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_, propagation_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mavros_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr planes_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_;
  tf2_ros::TransformBroadcaster broadcaster_;
  nav_msgs::msg::Path path_;
};

}  // namespace livo_atlas::ros2

#endif  // LIVO_ATLAS_ROS2_LIVO_PUBLISHER_H_
