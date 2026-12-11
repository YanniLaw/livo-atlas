#include "livo_atlas/app/livo_node.h"

#include <ros/message_event.h>

#include <cstdint>
#include <exception>
#include <optional>
#include <string>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/ros1/measurement_conversions.h"
#include "livo_atlas/ros_common/input_diagnostics.h"
#include "livo_atlas/ros_common/slam_status_messages.h"
#include "livo_atlas/ros_common/topic_limits.h"

namespace livo_atlas::app {
namespace {

using ros_detail::InputDiagnostics;
using ros_integration::ConvertImage;
using ros_integration::ConvertImu;
using ros_integration::ConvertLivox;
using ros_integration::ConvertPointCloud;

template <typename Message, typename Sample, typename Converter>
ros::Subscriber SubscribeSensor(ros::NodeHandle& node, const std::string& topic,
                                int depth, LivoSystem& system,
                                InputDiagnostics& diagnostics, Sensor sensor,
                                Converter convert) {
  using Event = ros::MessageEvent<const Message>;
  return node.subscribe<Message, const Event&>(
      topic, depth,
      [&system, &diagnostics, sensor, convert,
       connection = boost::shared_ptr<ros::M_string>(),
       sequence = std::uint32_t{0}](const Event& event) mutable {
        try {
          const auto& message = *event.getMessage();
          const auto& header = event.getConnectionHeaderPtr();
          const std::uint32_t delta = message.header.seq - sequence;
          // Only count forward gaps on the same publisher connection.
          if (header && header == connection && delta > 1 &&
              delta < 0x80000000u) {
            diagnostics.RecordTransportLoss(sensor, delta - 1);
          }
          connection = header;
          sequence = message.header.seq;
          ros_detail::ConvertAndEnqueue<Sample>(
              system, diagnostics, sensor,
              [&](Sample* sample) { return convert(message, sample); });
        } catch (...) {
          system.FailInput(std::current_exception());
          ros::requestShutdown();
        }
      });
}

}  // namespace

void LivoNode::SubscribeSensors() {
  auto& node = *ros_node_;
  const auto& options = config_.system;
  transport_.emplace(node);
  publisher_.emplace(options.frontend_mode(), config_.image_queue_size,
                     config_.map_publisher, options.stage_timing);
  publisher_->Initialize(node, *transport_);
  if (config_.publish_status) {
    slam_status_ =
        node.advertise<diagnostic_msgs::DiagnosticArray>("slam_status", 1);
  }
  if (options.lidar_enabled) {
    if (options.preprocess.lidar_type == kLivox) {
      lidar_ = SubscribeSensor<livox_ros_driver::CustomMsg, LidarScan>(
          node, config_.lidar_topic, ros_detail::kLidarQueueDepth, system_,
          diagnostics_, Sensor::kLidar,
          [offset = config_.lidar_time_offset](const auto& message,
                                               LidarScan* scan) {
            return ConvertLivox(message, offset, scan);
          });
    } else {
      lidar_ = SubscribeSensor<sensor_msgs::PointCloud2, LidarScan>(
          node, config_.lidar_topic, ros_detail::kLidarQueueDepth, system_,
          diagnostics_, Sensor::kLidar,
          [type = options.preprocess.lidar_type,
           offset = config_.lidar_time_offset](const auto& message,
                                               LidarScan* scan) {
            return ConvertPointCloud(message, type, offset, scan);
          });
    }
  }
  if (options.frontend.imu.enabled) {
    imu_ = SubscribeSensor<sensor_msgs::Imu, Imu>(
        node, config_.imu_topic, ros_detail::kImuQueueDepth, system_,
        diagnostics_, Sensor::kImu, [](const auto& message, Imu* imu) {
          *imu = ConvertImu(message);
          return std::string{};
        });
  }
  if (options.image_enabled) {
    image_ = SubscribeSensor<sensor_msgs::Image, TimedImage>(
        node, config_.image_topic, ros_detail::kImageQueueDepth, system_,
        diagnostics_, Sensor::kImage,
        [offset = config_.image_time_offset](const auto& message,
                                             TimedImage* image) {
          return ConvertImage(message, offset, image);
        });
  }
  LOG(INFO) << "livo_atlas frontend ready path_max_poses="
            << ros_detail::kMaxPathPoses;
}

void LivoNode::PublishResult(const FrontendResult& result,
                             const ColoredCloud::ConstPtr& colored_cloud,
                             double frontend_seconds,
                             const std::optional<MapCorrection>& correction) {
  const bool publish = ros::ok();
  if (publish) publisher_->Publish(result, colored_cloud, correction);
  ros_detail::LogFrontendUpdate(result.kind, frontend_seconds, publish);
}

void LivoNode::PublishImu(const PropagationResult& result) {
  if (!ros::ok()) return;
  ros::Time stamp;
  stamp.fromSec(result.timestamp);
  publisher_->PublishImuPropagation(result.state, stamp);
  if (diagnostics_.stage_timing()) {
    ros_detail::LogPropagationInterval(&last_imu_publish_time_);
  }
}

void LivoNode::Fail(std::exception_ptr error) {
  system_.FailInput(std::move(error));
}

void LivoNode::PublishSlamStatus(const SlamStatus& status) {
  if (!ros::ok()) return;
  slam_status_.publish(
      ros_detail::MakeSlamStatusMessage<diagnostic_msgs::DiagnosticArray>(
          status, ros::Time::now()));
}

}  // namespace livo_atlas::app
