#include <gtest/gtest.h>

#include <chrono>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <filesystem>
#include <future>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <stdexcept>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>
#include <utility>
#include <vector>

#include "core/fixtures.h"
#include "livo_atlas/app/livo_node.h"
#include "livo_atlas/core/livo_config.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros2/livo_config.h"
#include "livo_atlas/ros2/measurement_conversions.h"
#include "livo_atlas/ros_common/input_diagnostics.h"
#include "livo_atlas/ros_common/slam_status_messages.h"
#include "ros2/fixtures.h"
#include "ros2/global_output_test_support.h"
#include "ros_common/processing_test_support.h"

namespace livo_atlas::ros2 {

TEST(Ros2NodeTest, ReportsLoopBudgetAsWarning) {
  SlamStatus status;
  status.loop_state = LoopState::kBudgetReached;
  status.wait_reason = SyncWaitReason::kImuCoverage;
  status.oldest_backend_wait = std::chrono::milliseconds(5);
  status.lidar_rollback_rejections = 2;
  const rclcpp::Time stamp(10, 0, RCL_ROS_TIME);
  const auto message =
      ros_detail::MakeSlamStatusMessage<diagnostic_msgs::msg::DiagnosticArray>(
          status, stamp);
  ASSERT_EQ(message.status.size(), 1u);
  EXPECT_EQ(rclcpp::Time(message.header.stamp), stamp);
  const auto& item = message.status.front();
  EXPECT_EQ(item.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  ASSERT_EQ(item.values.size(), 7u);
  EXPECT_EQ(item.values[0].value, "imu_coverage");
  EXPECT_EQ(item.values[1].value, "budget_reached");
  EXPECT_DOUBLE_EQ(std::stod(item.values[3].value), 5);
  EXPECT_EQ(item.values.back().key, "lidar_rollback_rejections");
  EXPECT_EQ(item.values.back().value, "2");
}

TEST(Ros2NodeTest, ReportsStartupBufferOverflow) {
  auto params = test::Parameters(
      (std::filesystem::temp_directory_path() / "startup-report-test")
          .string());
  rclcpp::Node node("startup_report",
                    rclcpp::NodeOptions().parameter_overrides(params));
  auto config = ReadLivoConfig(node);
  config.system.frontend.imu.enabled = true;
  LivoSystem session(config.system);
  ros_detail::InputDiagnostics diagnostics(config.system.stage_timing);
  const cv::Mat image(1, 1, CV_8UC3, cv::Scalar(1, 2, 3));
  for (int i = 0; i < 2001; ++i)
    ASSERT_TRUE(session.AddImu(
        {100 + i * .001, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  for (int i = 0; i < 9; ++i)
    ASSERT_TRUE(session.AddImage({100 + i * .03, image}));
  session.Finish();
  testing::internal::CaptureStderr();
  diagnostics.LogSensorStats(session);
  const auto output = testing::internal::GetCapturedStderr();
  EXPECT_NE(output.find("lidar=0 imu=0 image=0"), std::string::npos);
  EXPECT_NE(output.find("imu_buffered=2001 image_buffered=9"),
            std::string::npos);
  EXPECT_NE(output.find("imu_evicted=1 image_evicted=1 imu_rejected=0"),
            std::string::npos);
}

TEST(Ros2NodeTest,
     PollsBackgroundOutputsWhileWaitingAndPropagatesErrors) {
  auto params = test::Parameters(
      (std::filesystem::temp_directory_path() /
       ("output-poll-" +
        std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count())))
          .string());
  rclcpp::Node node("output_poll",
                    rclcpp::NodeOptions().parameter_overrides(params));
  const auto config = ReadLivoConfig(node);
  LivoSystem system(config.system);
  ros_detail::ProcessingEvents events;
  int calls = 0;
  ros_detail::ProcessingCallbacks callbacks;
  callbacks.poll_outputs = [&] {
    if (++calls == 2) throw 47;
  };
  EXPECT_THROW(ros_detail::RunProcessing(system, events, callbacks), int);
  EXPECT_EQ(calls, 2);
  system.Finish();
}

TEST(Ros2NodeTest, BackgroundOutputFailureShutsDownItsContext) {
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);
  context->init(0, nullptr, init_options);
  auto node = std::make_shared<rclcpp::Node>(
      "output_poll_failure", rclcpp::NodeOptions().context(context));
  LivoConfig parameters;
  parameters.system = test::Options(FrontendMode::kLidarOnly);
  app::LivoNode adapter(node, parameters);
  auto& system = ros_test::LivoNodeAccess::System(adapter);
  int calls = 0;
  ros_test::ProcessingThread owner(
      adapter,
      /*publish_global_pose=*/false, [&] {
        ++calls;
        throw std::runtime_error("background output polling failed");
      });

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (context->is_valid() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  owner.Stop();
  EXPECT_EQ(calls, 1);
  EXPECT_FALSE(context->is_valid());
  EXPECT_TRUE(rclcpp::ok());
  EXPECT_THROW(system.RethrowInputFailure(), std::runtime_error);
  EXPECT_THROW(system.DrainSensors(), std::runtime_error);
  EXPECT_THROW(system.Finish(), std::runtime_error);
  EXPECT_FALSE(system.IsFinished());
}

TEST(Ros2NodeTest, UsesFixedSensorQosWithLegacyParameterOverrides) {
  const auto id = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto directory = std::filesystem::temp_directory_path() /
                         ("sensor_qos_" + std::to_string(id));
  auto params = test::Parameters(directory.string());
  params.emplace_back("qos.lidar_depth", 1);
  params.emplace_back("qos.imu_depth", 1);
  params.emplace_back("qos.image_depth", 1);
  params.emplace_back("qos.reliability", "reliable");
  params.emplace_back("publish.path.max_poses", 3);
  auto node = std::make_shared<rclcpp::Node>(
      "sensor_qos", rclcpp::NodeOptions().parameter_overrides(params));
  const auto options = ReadLivoConfig(*node);
  app::LivoNode mapper(node, options);
  const std::pair<std::string, std::size_t> expected_depths[] = {
      {options.lidar_topic, 100},
      {options.imu_topic, 2000},
      {options.image_topic, 20}};
  for (const auto& expected : expected_depths) {
    const auto& topic = expected.first;
    SCOPED_TRACE(topic);
    rclcpp::SubscriptionBase::SharedPtr sensor;
    node->get_node_base_interface()->for_each_callback_group(
        [&](const rclcpp::CallbackGroup::SharedPtr& group) {
          if (!sensor) {
            sensor = group->find_subscription_ptrs_if([&](const auto& sub) {
              return sub->get_topic_name() == topic;
            });
          }
        });
    ASSERT_TRUE(sensor);
    const auto profile = sensor->get_actual_qos().get_rmw_qos_profile();
    EXPECT_EQ(profile.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
    EXPECT_EQ(profile.depth, expected.second);
    EXPECT_EQ(profile.reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  }
  for (const auto* key : {"qos.lidar_depth", "qos.imu_depth", "qos.image_depth",
                          "qos.reliability", "publish.path.max_poses"}) {
    EXPECT_FALSE(node->has_parameter(key)) << key;
  }
  EXPECT_TRUE(mapper.Finish());
  std::filesystem::remove_all(directory);
}

TEST(Ros2NodeTest, ReplayCanRequestReliableImagesByTopic) {
  const auto directory =
      std::filesystem::temp_directory_path() / "livo_atlas_tests/replay_qos";
  auto params = test::Parameters(directory.string());
  params.emplace_back("common.img_topic", "/replay/image");
  params.emplace_back("qos_overrides./replay/image.subscription.reliability",
                      "reliable");
  auto node = std::make_shared<rclcpp::Node>(
      "replay_qos", rclcpp::NodeOptions().parameter_overrides(params));
  app::LivoNode mapper(node, ReadLivoConfig(*node));

  const auto endpoints = node->get_subscriptions_info_by_topic("/replay/image");
  ASSERT_EQ(endpoints.size(), 1u);
  EXPECT_EQ(endpoints.front().qos_profile().reliability(),
            rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_TRUE(mapper.Finish());
  std::filesystem::remove_all(directory);
}

TEST(Ros2NodeTest, ActualDdsPublishesLidarPoseCloudAndTransform) {
  auto params = test::Parameters(
      (std::filesystem::temp_directory_path() / "livo_atlas_tests/dds")
          .string());
  params.emplace_back("common.img_en", 0);
  params.emplace_back("common.imu_topic", "/p4_test/imu");
  params.emplace_back("common.lid_topic", "/p4_test/lidar");
  params.emplace_back("preprocess.point_filter_num", 1);
  auto node = std::make_shared<rclcpp::Node>(
      "laserMapping", rclcpp::NodeOptions().parameter_overrides(params));
  const auto config = ReadLivoConfig(*node);
  app::LivoNode mapper(node, config);
  auto& session = ros_test::LivoNodeAccess::System(mapper);
  ros_test::ProcessingThread owner(mapper);
  auto peer = std::make_shared<rclcpp::Node>("p4_dds_peer");
  int poses = 0, clouds = 0, transforms = 0;
  auto odom = peer->create_subscription<nav_msgs::msg::Odometry>(
      "/aft_mapped_to_init", 10,
      [&](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        EXPECT_EQ(message->header.frame_id, "camera_init");
        EXPECT_EQ(message->child_frame_id, "aft_mapped");
        EXPECT_TRUE(std::isfinite(message->pose.pose.position.x));
        ++poses;
      });
  auto cloud = peer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/cloud_registered", 10,
      [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
        EXPECT_EQ(message->header.frame_id, "camera_init");
        EXPECT_FALSE(message->fields.empty());
        ++clouds;
      });
  auto tf = peer->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 10, [&](tf2_msgs::msg::TFMessage::ConstSharedPtr message) {
        if (!message->transforms.empty()) {
          EXPECT_EQ(message->transforms.front().child_frame_id, "aft_mapped");
          ++transforms;
        }
      });
  auto sensor = peer->create_publisher<livox_ros_driver2::msg::CustomMsg>(
      "/p4_test/lidar", rclcpp::SensorDataQoS());
  auto replay = peer->create_publisher<livox_ros_driver2::msg::CustomMsg>(
      "/p4_test/lidar", rclcpp::QoS(10).reliable());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(peer);
  executor.add_node(node);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while ((!sensor->get_subscription_count() ||
          !replay->get_subscription_count()) &&
         std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(sensor->get_subscription_count(), 1u);
  ASSERT_EQ(replay->get_subscription_count(), 1u);
  for (int frame = 0; frame < 3; ++frame) {
    livox_ros_driver2::msg::CustomMsg message;
    message.header.stamp = FromSeconds(100 + frame * .25);
    const auto scan = test::Scan(100);
    for (const auto& p : std::get<std::vector<LivoxPoint>>(scan.points)) {
      livox_ros_driver2::msg::CustomPoint q;
      q.x = p.x;
      q.y = p.y;
      q.z = p.z;
      q.line = p.line;
      q.tag = p.tag;
      q.offset_time = p.offset_time;
      message.points.push_back(q);
    }
    message.point_num = message.points.size();
    const auto& publisher = frame == 0 ? sensor : replay;
    publisher->publish(message);
    const auto receive_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((poses <= frame || clouds <= frame || transforms <= frame) &&
           std::chrono::steady_clock::now() < receive_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
  EXPECT_EQ(poses, 3);
  EXPECT_EQ(clouds, 3);
  EXPECT_EQ(transforms, 3);
  owner.Stop();
  ASSERT_NO_THROW(session.DrainSensors());
  testing::internal::CaptureStderr();
  session.Finish();
  ros_test::LivoNodeAccess::Diagnostics(mapper).LogSensorStats(session);
  const auto output = testing::internal::GetCapturedStderr();
  EXPECT_NE(output.find("lidar=3 imu=0 image=0"), std::string::npos);
}
}  // namespace livo_atlas::ros2

namespace livo_atlas::ros2 {
TEST(Ros2NodeTest, PublishesFromTheOwnedSystem) {
  auto params = test::Parameters(
      (std::filesystem::temp_directory_path() / "livo_atlas_tests/injected")
          .string());
  params.emplace_back("common.img_en", 0);
  params.emplace_back("preprocess.point_filter_num", 1);
  auto node = std::make_shared<rclcpp::Node>(
      "injected_runtime", rclcpp::NodeOptions().parameter_overrides(params));
  const auto config = ReadLivoConfig(*node);
  app::LivoNode adapter(node, config);
  auto& session = ros_test::LivoNodeAccess::System(adapter);
  auto peer = std::make_shared<rclcpp::Node>("injected_peer");
  int poses = 0;
  auto sub = peer->create_subscription<nav_msgs::msg::Odometry>(
      "/aft_mapped_to_init", 10,
      [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        EXPECT_TRUE(std::isfinite(msg->pose.pose.position.x));
        ++poses;
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(peer);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (sub->get_publisher_count() == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(sub->get_publisher_count(), 0u);
  ASSERT_TRUE(session.AddLidar(test::Scan(100)));
  const auto result = ros_test::PublishResults(adapter);
  ASSERT_EQ(session.ProcessSensors(result).sync_status,
            SyncStatus::kReady);
  while (poses == 0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(poses, 1);
  session.Finish();
}

TEST(Ros2NodeTest, DrainsAConversionThatStartedBeforeStop) {
  auto node = std::make_shared<rclcpp::Node>("conversion_at_stop");
  LivoConfig parameters;
  parameters.system = test::Options(FrontendMode::kLidarOnly);
  app::LivoNode adapter(node, parameters);
  auto& system = ros_test::LivoNodeAccess::System(adapter);
  auto& diagnostics = ros_test::LivoNodeAccess::Diagnostics(adapter);
  ros_test::ProcessingThread owner(adapter);

  std::promise<void> converting;
  auto entered = converting.get_future();
  std::promise<void> release;
  auto resume = release.get_future();
  auto callback = std::async(std::launch::async, [&] {
    ros_detail::ConvertAndEnqueue<LidarScan>(
        system, diagnostics, Sensor::kLidar, [&](LidarScan* scan) {
          converting.set_value();
          resume.wait();
          *scan = test::Scan(100);
          return std::string{};
        });
  });
  const auto conversion_state = entered.wait_for(std::chrono::seconds(1));
  owner.Stop();
  release.set_value();
  callback.get();
  ASSERT_EQ(conversion_state, std::future_status::ready);

  testing::internal::CaptureStderr();
  EXPECT_TRUE(adapter.Finish());
  const auto output = testing::internal::GetCapturedStderr();
  EXPECT_NE(output.find("lidar=1 imu=0 image=0"), std::string::npos);
  EXPECT_NE(output.find("livo_atlas update kind=lio"), std::string::npos);
  EXPECT_NE(output.find("ros_published=0"), std::string::npos);
  EXPECT_FALSE(system.Enqueue(test::Scan(100.25)));
}
}  // namespace livo_atlas::ros2

namespace livo_atlas::ros2::test_support {
namespace {

class GlobalNodeTest : public GlobalOutputTest {
 protected:
  void OpenNode() {
    LivoConfig parameters;
    auto options = ::livo_atlas::test::Options(FrontendMode::kLidarOnly);
    options.keyframes.enabled = options.submaps.enabled = true;
    options.keyframes.time_threshold = 0;
    options.submap_mode = SubmapMode::kOnline;
    directory_ = options.exporter.directory;
    parameters.system = PrepareSystemOptions(options);
    parameters.map_publisher = {true, true, "map"};
    mapper_ = std::make_unique<app::LivoNode>(node_, parameters);
    system_ = &ros_test::LivoNodeAccess::System(*mapper_);
    ASSERT_TRUE(Wait([&] {
      return odom_sub_->get_publisher_count() && tf_sub_->get_publisher_count();
    }));
    // The node must advertise this, independent of backend build options.
    ASSERT_TRUE(Wait([&] { return global_sub_->get_publisher_count(); }));
  }

  void Commit(double shift) {
    const auto snapshot = system_->GetPoseSnapshot();
    PoseUpdate update{snapshot->version, snapshot->frame_count, snapshot->poses,
                      PoseTailPolicy::kProjectedLastOptimizedAnchor};
    for (auto& pose : update.poses) pose.map_from_body.translation.x() += shift;
    system_->ApplyPoseUpdate(update);
  }

  SyncStatus ProcessAndPoll() {
    const auto result =
        ros_test::PublishResults(*mapper_, /*publish_global_pose=*/true);
    const auto step = system_->ProcessSensors(result);
    ++polls_;
    if (pending_shift_ != 0 && system_->GetPoseFrontier().frame_count > 0) {
      Commit(pending_shift_);
      pending_shift_ = 0;
    }
    return step.sync_status;
  }

  void Sample(int i) {
    ASSERT_TRUE(system_->AddLidar(::livo_atlas::test::Scan(100 + .25 * i)));
    ASSERT_EQ(ProcessAndPoll(), SyncStatus::kReady);
    ASSERT_TRUE(Wait(
        [&] { return odometry_.size() == static_cast<std::size_t>(i + 1); }));
    Drain();
  }

  void TearDown() override {
    if (system_) system_->Finish();
    mapper_.reset();
    std::filesystem::remove_all(directory_);
  }

  std::filesystem::path directory_;
  std::unique_ptr<app::LivoNode> mapper_;
  LivoSystem* system_ = nullptr;
  int polls_ = 0;
  double pending_shift_ = 0;
};

TEST_F(GlobalNodeTest, GlobalOutputTracksOnlyCommittedOwnerVersion) {
  OpenNode();
  ASSERT_FALSE(HasFatalFailure());
  pending_shift_ = 3;
  Sample(0);
  ASSERT_FALSE(HasFatalFailure());
  ASSERT_EQ(global_.size(), 1);
  ASSERT_EQ(transforms_.size(), 1);
  ASSERT_EQ(transforms_[0].transforms.size(), 2);
  EXPECT_DOUBLE_EQ(transforms_[0].transforms[0].transform.translation.x, 0);
  EXPECT_NEAR(global_[0].pose.position.x, odometry_[0].pose.pose.position.x,
              1e-9);
  ASSERT_TRUE(Wait([&] {
    if (pending_shift_ != 0)
      EXPECT_EQ(ProcessAndPoll(), SyncStatus::kWaiting);
    return pending_shift_ == 0;
  }));
  EXPECT_EQ(system_->GetMapCorrection().pose_version, 1u);
  Sample(1);
  ASSERT_FALSE(HasFatalFailure());
  ASSERT_EQ(global_.size(), 2);
  EXPECT_NEAR(global_[1].pose.position.x, odometry_[1].pose.pose.position.x + 3,
              1e-9);
  EXPECT_NEAR(transforms_[1].transforms[0].transform.translation.x, 3, 1e-9);
  const auto first_count = system_->GetMapCorrection().frame_count;
  pending_shift_ = 4;
  const int before = polls_;
  EXPECT_EQ(ProcessAndPoll(), SyncStatus::kWaiting);
  EXPECT_GT(polls_, before);
  EXPECT_EQ(system_->GetMapCorrection().pose_version, 2u);
  Drain();
  EXPECT_EQ(global_.size(), 2);
  EXPECT_EQ(transforms_.size(), 2);
  Sample(2);
  ASSERT_FALSE(HasFatalFailure());
  ASSERT_EQ(global_.size(), 3);
  EXPECT_NEAR(global_[2].pose.position.x, odometry_[2].pose.pose.position.x + 7,
              1e-9);
  EXPECT_NEAR(transforms_[2].transforms[0].transform.translation.x, 7, 1e-9);
  EXPECT_GE(system_->GetMapCorrection().frame_count, first_count);
  EXPECT_EQ(system_->GetMapCorrection().pose_version, 2u);
}

TEST_F(GlobalNodeTest, FinalDrainDoesNotInventPublication) {
  OpenNode();
  ASSERT_FALSE(HasFatalFailure());
  Sample(0);
  ASSERT_FALSE(HasFatalFailure());
  ASSERT_EQ(global_.size(), 1);
  // Keep the observer and publisher alive across the final drain.
  system_->DrainSensors();
  system_->SealInput();
  // The owner can still commit a finished backend result after input is sealed.
  Commit(5);
  system_->Finish();
  EXPECT_EQ(system_->GetMapCorrection().pose_version, 1u);
  EXPECT_TRUE(std::filesystem::is_regular_file(
      directory_ / "keyframes/online_submaps/poses/1.yml"));
  Drain();
  EXPECT_EQ(global_.size(), 1);
  EXPECT_EQ(transforms_.size(), 1);
  EXPECT_EQ(odometry_.size(), 1);
}

}  // namespace
}  // namespace livo_atlas::ros2::test_support
