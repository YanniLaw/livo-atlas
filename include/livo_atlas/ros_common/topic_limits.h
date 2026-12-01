#ifndef LIVO_ATLAS_ROS_COMMON_TOPIC_LIMITS_H_
#define LIVO_ATLAS_ROS_COMMON_TOPIC_LIMITS_H_

namespace livo_atlas::ros_detail {

inline constexpr int kLidarQueueDepth = 100;
inline constexpr int kImuQueueDepth = 2000;
inline constexpr int kImageQueueDepth = 20;
inline constexpr int kMaxPathPoses = 2000;

}  // namespace livo_atlas::ros_detail

#endif  // LIVO_ATLAS_ROS_COMMON_TOPIC_LIMITS_H_
