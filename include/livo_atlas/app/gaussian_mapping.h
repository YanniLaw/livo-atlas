#ifndef LIVO_ATLAS_APP_GAUSSIAN_MAPPING_H_
#define LIVO_ATLAS_APP_GAUSSIAN_MAPPING_H_

#include <cstdint>
#include <memory>

namespace ros {
class NodeHandle;
}  // namespace ros

namespace rclcpp {
class Node;
}  // namespace rclcpp

namespace livo_atlas {

class GaussianRenderDispatcher;
class LivoSystem;
class OnlineGaussianMapper;
struct LivoConfig;
struct OnlineGaussianOptions;
struct OnlineSubmapDelta;

namespace ros1 {
class GaussianRenderPublisher;
}  // namespace ros1

namespace ros2 {
class GaussianRenderPublisher;
}  // namespace ros2

namespace app {

class GaussianViewBridge;

#if LIVO_ATLAS_ROS_VERSION == 1
using RosNode = ::ros::NodeHandle;
using GaussianRenderPublisher = ros1::GaussianRenderPublisher;
#elif LIVO_ATLAS_ROS_VERSION == 2
using RosNode = rclcpp::Node;
using GaussianRenderPublisher = ros2::GaussianRenderPublisher;
#endif

// Connects committed SLAM updates to Gaussian mapping and ROS previews.
class GaussianMapping {
 public:
  // Check build support and paths before constructing the LIVO system.
  static void ValidateConfig(const LivoConfig& config);

  GaussianMapping(RosNode& node, LivoSystem& system, const LivoConfig& config);
  ~GaussianMapping();

  GaussianMapping(const GaussianMapping&) = delete;
  GaussianMapping& operator=(const GaussianMapping&) = delete;

  void ObserveDelta(const OnlineSubmapDelta& update);
  void Poll();
  void StopPreview();
  bool Finish(const OnlineGaussianOptions& options);

 private:
#if LIVO_ATLAS_HAS_LINUX_GAUSSIAN_BRIDGE
  std::unique_ptr<OnlineGaussianMapper> mapper_;
  // The publisher outlives the output worker, including stack unwinding.
  std::unique_ptr<GaussianRenderPublisher> render_publisher_;
  std::unique_ptr<GaussianRenderDispatcher> render_dispatcher_;
  std::unique_ptr<GaussianViewBridge> free_camera_;
  std::uint64_t logged_render_job_id_ = 0;
  std::uint64_t logged_wait_change_count_ = 0;
#endif
};

}  // namespace app
}  // namespace livo_atlas

#endif  // LIVO_ATLAS_APP_GAUSSIAN_MAPPING_H_
