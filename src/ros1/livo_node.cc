#include "livo_atlas/ros1/livo_node.h"

#include <ros/message_event.h>

#include <cstdint>
#include <exception>
#include <optional>
#include <string>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/ros1/measurement_conversions.h"
#include "ros_common/input_diagnostics.h"

namespace livo_atlas::ros1 {
namespace {

using ros_detail::Sensor;
using ros_detail::SensorDispatcher;

template <typename Message, typename Sample, typename Converter>
ros::Subscriber SubscribeSensor(ros::NodeHandle& node, const std::string& topic,
                                int depth, SensorDispatcher& dispatcher,
                                Sensor sensor, Converter convert) {
  using Event = ros::MessageEvent<const Message>;
  return node.subscribe<Message, const Event&>(
      topic, depth,
      [&dispatcher, sensor, convert,
       connection = boost::shared_ptr<ros::M_string>(),
       sequence = std::uint32_t{0}](const Event& event) mutable {
        try {
          const auto& message = *event.getMessage();
          const auto& header = event.getConnectionHeaderPtr();
          const std::uint32_t delta = message.header.seq - sequence;
          // Only count forward gaps on the same publisher connection.
          if (header && header == connection && delta > 1 &&
              delta < 0x80000000u) {
            dispatcher.RecordTransportLoss(sensor, delta - 1);
          }
          connection = header;
          sequence = message.header.seq;
          ros_detail::ConvertAndEnqueue<Sample>(
              dispatcher, sensor,
              [&](Sample* sample) { return convert(message, sample); });
        } catch (...) {
          dispatcher.Fail(std::current_exception());
          ros::requestShutdown();
        }
      });
}

}  // namespace

LivoNode::LivoNode(ros::NodeHandle& node, const NodeOptions& parameters,
                   SensorDispatcher& dispatcher)
    : transport_(node),
      publisher_(parameters.livo.system.frontend_mode(),
                 parameters.livo.image_queue_size,
                 parameters.livo.global_output, parameters.livo.path_max_poses,
                 parameters.livo.system.stage_timing),
      dispatcher_(dispatcher),
      stage_timing_(parameters.livo.system.stage_timing) {
  publisher_.Initialize(node, transport_);
  const auto& config = parameters.livo;
  const auto& options = config.system;
  const auto& depths = config.subscription_depths;
  if (options.lidar_enabled) {
    if (options.preprocess.lidar_type == kLivox) {
      lidar_ = SubscribeSensor<livox_ros_driver::CustomMsg, LidarScan>(
          node, config.lidar_topic, depths.lidar, dispatcher_, Sensor::kLidar,
          ConvertLivox);
    } else {
      lidar_ = SubscribeSensor<sensor_msgs::PointCloud2, LidarScan>(
          node, config.lidar_topic, depths.lidar, dispatcher_, Sensor::kLidar,
          [type = options.preprocess.lidar_type,
           offset = config.lidar_time_offset](const auto& message,
                                              LidarScan* scan) {
            return ConvertPointCloud(message, type, offset, scan);
          });
    }
  }
  if (options.frontend.imu.enabled) {
    imu_ = SubscribeSensor<sensor_msgs::Imu, Imu>(
        node, config.imu_topic, depths.imu, dispatcher_, Sensor::kImu,
        [](const auto& message, Imu* imu) {
          *imu = ConvertImu(message);
          return std::string{};
        });
  }
  if (options.image_enabled) {
    image_ = SubscribeSensor<sensor_msgs::Image, TimedImage>(
        node, config.image_topic, depths.image, dispatcher_, Sensor::kImage,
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
  const bool publish = ros::ok();
  if (publish) publisher_.Publish(result, colored_cloud, correction);
  ros_detail::LogFrontendUpdate(result.kind, elapsed, publish);
}

void LivoNode::PublishImu(const PropagationResult& result) {
  if (!ros::ok()) return;
  ros::Time stamp;
  stamp.fromSec(result.timestamp);
  publisher_.PublishImuPropagation(result.state, stamp);
  if (stage_timing_) {
    ros_detail::LogPropagationInterval(&last_propagation_);
  }
}

void LivoNode::Fail(std::exception_ptr error) {
  dispatcher_.Fail(std::move(error));
}

LivoNode::~LivoNode() = default;

}  // namespace livo_atlas::ros1
