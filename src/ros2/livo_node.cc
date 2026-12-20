#include "livo_atlas/app/livo_node.h"

#include <exception>
#include <optional>
#include <rclcpp/event_handler.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/qos_overriding_options.hpp>
#include <string>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/ros2/measurement_conversions.h"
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

void StopOnFailure(LivoSystem& system, rclcpp::Context& context,
                   std::exception_ptr error) {
  system.FailInput(std::move(error));
  try {
    context.shutdown("LIVO callback failed");
  } catch (const std::exception& error) {
    LOG(ERROR) << "ROS2 shutdown failed: " << error.what();
  } catch (...) {
    LOG(ERROR) << "ROS2 shutdown failed: unknown exception";
  }
}

template <typename Message, typename Sample, typename Converter>
typename rclcpp::Subscription<Message>::SharedPtr SubscribeSensor(
    rclcpp::Node& node, const std::string& topic, int depth,
    rclcpp::CallbackGroup::SharedPtr group, LivoSystem& system,
    InputDiagnostics& diagnostics, Sensor sensor, Converter convert) {
  const auto qos = rclcpp::SensorDataQoS().keep_last(depth);
  rclcpp::SubscriptionOptions options;
  // Allow reliable replay while keeping SensorDataQoS for live input.
  options.qos_overriding_options =
      rclcpp::QosOverridingOptions({rclcpp::QosPolicyKind::Reliability});
  options.callback_group = std::move(group);
  options.event_callbacks.message_lost_callback =
      [&diagnostics, sensor](rclcpp::QOSMessageLostInfo& info) {
        if (info.total_count_change > 0) {
          diagnostics.RecordTransportLoss(sensor, info.total_count_change);
        }
      };
  auto callback = [&system, &diagnostics, sensor, convert,
                   context = node.get_node_base_interface()->get_context()](
                      typename Message::ConstSharedPtr message) {
    try {
      ros_detail::ConvertAndEnqueue<Sample>(
          system, diagnostics, sensor,
          [&](Sample* sample) { return convert(*message, sample); });
    } catch (...) {
      StopOnFailure(system, *context, std::current_exception());
    }
  };
  try {
    return node.create_subscription<Message>(topic, qos, callback, options);
  } catch (const rclcpp::UnsupportedEventTypeException&) {
    LOG(INFO) << "ROS2 message loss events unavailable for " << topic;
    options.event_callbacks.message_lost_callback = {};
    return node.create_subscription<Message>(topic, qos, callback, options);
  }
}

}  // namespace

void LivoNode::SubscribeSensors() {
  auto& node = *ros_node_;
  const auto& options = config_.system;
  context_ = node.get_node_base_interface()->get_context();
  if (config_.publish_status) {
    slam_status_ = node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "slam_status", 1);
  }
  publisher_.emplace(node, options.frontend_mode(), config_.image_queue_size,
                     config_.map_publisher, options.stage_timing);
  // Preserve ordering within each subscription while conversions run in parallel.
  constexpr auto kExclusive = rclcpp::CallbackGroupType::MutuallyExclusive;
  if (options.lidar_enabled) {
    lidar_group_ = node.create_callback_group(kExclusive);
    if (options.preprocess.lidar_type == kLivox) {
      livox_ = SubscribeSensor<livox_ros_driver2::msg::CustomMsg, LidarScan>(
          node, config_.lidar_topic, ros_detail::kLidarQueueDepth, lidar_group_,
          system_, diagnostics_, Sensor::kLidar,
          [offset = config_.lidar_time_offset](const auto& message,
                                               LidarScan* scan) {
            return ConvertLivox(message, offset, scan);
          });
    } else {
      cloud_ = SubscribeSensor<sensor_msgs::msg::PointCloud2, LidarScan>(
          node, config_.lidar_topic, ros_detail::kLidarQueueDepth, lidar_group_,
          system_, diagnostics_, Sensor::kLidar,
          [type = options.preprocess.lidar_type,
           offset = config_.lidar_time_offset](const auto& message,
                                               LidarScan* scan) {
            return ConvertPointCloud(message, type, offset, scan);
          });
    }
  }
  if (options.frontend.imu.enabled) {
    imu_group_ = node.create_callback_group(kExclusive);
    imu_ = SubscribeSensor<sensor_msgs::msg::Imu, Imu>(
        node, config_.imu_topic, ros_detail::kImuQueueDepth, imu_group_,
        system_, diagnostics_, Sensor::kImu, [](const auto& message, Imu* imu) {
          *imu = ConvertImu(message);
          return std::string{};
        });
  }
  if (options.image_enabled) {
    image_group_ = node.create_callback_group(kExclusive);
    image_ = SubscribeSensor<sensor_msgs::msg::Image, TimedImage>(
        node, config_.image_topic, ros_detail::kImageQueueDepth, image_group_,
        system_, diagnostics_, Sensor::kImage,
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
  const bool publish = context_->is_valid();
  if (publish) publisher_->Publish(result, colored_cloud, correction);
  ros_detail::LogFrontendUpdate(result.kind, frontend_seconds, publish);
}

void LivoNode::PublishImu(const PropagationResult& result) {
  if (!context_->is_valid()) return;
  publisher_->PublishImuPropagation(result.state, result.timestamp);
  if (diagnostics_.stage_timing()) {
    ros_detail::LogPropagationInterval(&last_imu_publish_time_);
  }
}

void LivoNode::PublishSlamStatus(const SlamStatus& status) {
  if (!context_->is_valid()) return;
  slam_status_->publish(
      ros_detail::MakeSlamStatusMessage<diagnostic_msgs::msg::DiagnosticArray>(
          status, ros_node_->now()));
}

void LivoNode::Fail(std::exception_ptr error) {
  StopOnFailure(system_, *context_, std::move(error));
}

}  // namespace livo_atlas::app
