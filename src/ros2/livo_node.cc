#include "livo_atlas/ros2/livo_node.h"

#include <chrono>
#include <exception>
#include <optional>
#include <rclcpp/qos_event.hpp>
#include <string>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/ros2/measurement_conversions.h"
#include "ros_common/input_diagnostics.h"

namespace livo_atlas::ros2 {
namespace {

using ros_detail::Sensor;
using ros_detail::SensorDispatcher;

void StopOnFailure(SensorDispatcher& dispatcher, rclcpp::Context& context,
                   std::exception_ptr error) {
  dispatcher.Fail(std::move(error));
  try {
    context.shutdown("LIVO callback failed");
  } catch (const std::exception& error) {
    LOG(ERROR) << "ROS2 shutdown failed: " << error.what();
  } catch (...) {
    LOG(ERROR) << "ROS2 shutdown failed: unknown exception";
  }
}

template <typename Callback>
void RunCallback(SensorDispatcher& dispatcher, rclcpp::Context& context,
                 Callback callback) {
  try {
    callback();
  } catch (...) {
    StopOnFailure(dispatcher, context, std::current_exception());
  }
}

template <typename Message, typename Sample, typename Converter>
typename rclcpp::Subscription<Message>::SharedPtr SubscribeSensor(
    rclcpp::Node& node, const std::string& topic, int depth,
    const std::string& reliability, rclcpp::CallbackGroup::SharedPtr group,
    SensorDispatcher& dispatcher, Sensor sensor, Converter convert) {
  auto qos = rclcpp::SensorDataQoS().keep_last(depth);
  if (reliability == "reliable") qos.reliable();
  rclcpp::SubscriptionOptions options;
  options.callback_group = std::move(group);
  options.event_callbacks.message_lost_callback =
      [&dispatcher, sensor](rclcpp::QOSMessageLostInfo& info) {
        if (info.total_count_change > 0) {
          dispatcher.RecordTransportLoss(sensor, info.total_count_change);
        }
      };
  auto callback = [&dispatcher, sensor, convert,
                   context = node.get_node_base_interface()->get_context()](
                      typename Message::ConstSharedPtr message) {
    RunCallback(dispatcher, *context, [&] {
      ros_detail::ConvertAndEnqueue<Sample>(
          dispatcher, sensor,
          [&](Sample* sample) { return convert(*message, sample); });
    });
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

LivoNode::LivoNode(rclcpp::Node& node, const NodeOptions& parameters,
                   SensorDispatcher& dispatcher)
    : publisher_(node, parameters.livo.system.frontend_mode(),
                 parameters.livo.image_queue_size,
                 parameters.livo.global_output, parameters.livo.path_max_poses,
                 parameters.livo.system.stage_timing),
      context_(node.get_node_base_interface()->get_context()),
      dispatcher_(dispatcher),
      stage_timing_(parameters.livo.system.stage_timing) {
  const auto& config = parameters.livo;
  const auto& options = config.system;
  const auto& depths = config.subscription_depths;
  // Preserve ordering within each subscription while conversions run in parallel.
  constexpr auto kExclusive = rclcpp::CallbackGroupType::MutuallyExclusive;
  if (options.lidar_enabled) {
    lidar_group_ = node.create_callback_group(kExclusive);
    if (options.preprocess.lidar_type == kLivox) {
      livox_ = SubscribeSensor<livox_ros_driver2::msg::CustomMsg, LidarScan>(
          node, config.lidar_topic, depths.lidar, parameters.reliability,
          lidar_group_, dispatcher_, Sensor::kLidar, ConvertLivox);
    } else {
      cloud_ = SubscribeSensor<sensor_msgs::msg::PointCloud2, LidarScan>(
          node, config.lidar_topic, depths.lidar, parameters.reliability,
          lidar_group_, dispatcher_, Sensor::kLidar,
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
        node, config.imu_topic, depths.imu, parameters.reliability, imu_group_,
        dispatcher_, Sensor::kImu, [](const auto& message, Imu* imu) {
          *imu = ConvertImu(message);
          return std::string{};
        });
  }
  if (options.image_enabled) {
    image_group_ = node.create_callback_group(kExclusive);
    image_ = SubscribeSensor<sensor_msgs::msg::Image, TimedImage>(
        node, config.image_topic, depths.image, parameters.reliability,
        image_group_, dispatcher_, Sensor::kImage,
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
  if (publish) publisher_.Publish(result, colored_cloud, correction);
  ros_detail::LogFrontendUpdate(result.kind, elapsed, publish);
}

void LivoNode::PublishImu(const PropagationResult& result) {
  if (!context_->is_valid()) return;
  publisher_.PublishImuPropagation(result.state, result.timestamp);
  if (stage_timing_) {
    ros_detail::LogPropagationInterval(&last_propagation_);
  }
}

void LivoNode::Fail(std::exception_ptr error) {
  StopOnFailure(dispatcher_, *context_, std::move(error));
}

LivoNode::~LivoNode() = default;

}  // namespace livo_atlas::ros2
