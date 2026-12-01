#include "app/livo_node.h"

#include <chrono>
#include <exception>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/qos_event.hpp>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/ros2/measurement_conversions.h"
#include "ros_common/input_diagnostics.h"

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
    const std::string& reliability, rclcpp::CallbackGroup::SharedPtr group,
    LivoSystem& system, InputDiagnostics& diagnostics, Sensor sensor,
    Converter convert) {
  auto qos = rclcpp::SensorDataQoS().keep_last(depth);
  if (reliability == "reliable") qos.reliable();
  rclcpp::SubscriptionOptions options;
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
  const auto& config = options_.livo;
  const auto& options = config.system;
  const auto& depths = config.subscription_depths;
  context_ = node.get_node_base_interface()->get_context();
  publisher_.emplace(node, options.frontend_mode(), config.image_queue_size,
                     config.global_output, config.path_max_poses,
                     options.stage_timing);
  // Preserve ordering within each subscription while conversions run in parallel.
  constexpr auto kExclusive = rclcpp::CallbackGroupType::MutuallyExclusive;
  if (options.lidar_enabled) {
    lidar_group_ = node.create_callback_group(kExclusive);
    if (options.preprocess.lidar_type == kLivox) {
      livox_ = SubscribeSensor<livox_ros_driver2::msg::CustomMsg, LidarScan>(
          node, config.lidar_topic, depths.lidar, options_.reliability,
          lidar_group_, system_, diagnostics_, Sensor::kLidar, ConvertLivox);
    } else {
      cloud_ = SubscribeSensor<sensor_msgs::msg::PointCloud2, LidarScan>(
          node, config.lidar_topic, depths.lidar, options_.reliability,
          lidar_group_, system_, diagnostics_, Sensor::kLidar,
          [type = options.preprocess.lidar_type,
           offset = config.lidar_time_offset](const auto& message,
                                              LidarScan* scan) {
            return ConvertPointCloud(message, type, offset, scan);
          });
    }
  }
  if (options.frontend.imu.enabled) {
    imu_group_ = node.create_callback_group(kExclusive);
    imu_ = SubscribeSensor<sensor_msgs::msg::Imu, Imu>(
        node, config.imu_topic, depths.imu, options_.reliability, imu_group_,
        system_, diagnostics_, Sensor::kImu, [](const auto& message, Imu* imu) {
          *imu = ConvertImu(message);
          return std::string{};
        });
  }
  if (options.image_enabled) {
    image_group_ = node.create_callback_group(kExclusive);
    image_ = SubscribeSensor<sensor_msgs::msg::Image, TimedImage>(
        node, config.image_topic, depths.image, options_.reliability,
        image_group_, system_, diagnostics_, Sensor::kImage,
        [offset = config.image_time_offset](const auto& message,
                                            TimedImage* image) {
          return ConvertImage(message, offset, image);
        });
  }
  LOG(INFO) << "livo_atlas frontend ready path_max_poses="
            << config.path_max_poses;
}

void LivoNode::PublishResult(
    const FrontendResult& result, const ColoredCloud::ConstPtr& colored_cloud,
    double elapsed, const std::optional<MapCorrection>& correction) {
  const bool publish = context_->is_valid();
  if (publish) publisher_->Publish(result, colored_cloud, correction);
  ros_detail::LogFrontendUpdate(result.kind, elapsed, publish);
}

void LivoNode::PublishImu(const PropagationResult& result) {
  if (!context_->is_valid()) return;
  publisher_->PublishImuPropagation(result.state, result.timestamp);
  if (diagnostics_.stage_timing()) {
    ros_detail::LogPropagationInterval(&last_propagation_);
  }
}

void LivoNode::Fail(std::exception_ptr error) {
  StopOnFailure(system_, *context_, std::move(error));
}

}  // namespace livo_atlas::app
