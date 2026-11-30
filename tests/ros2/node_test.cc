#include "livo_atlas/ros2/livo_node.h"

#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "core/fixtures.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/ros2/measurement_conversions.h"
#include "livo_atlas/ros2/node_options.h"
#include "ros2/fixtures.h"
#include "ros2/global_output_test_support.h"
#include "ros_common/input_diagnostics.h"
#include "ros_common/processing_test_support.h"

namespace livo_atlas::ros2 {

TEST(Ros2NodeTest, ReportsStartupBufferOverflow) {
  auto params = test::Parameters(
      (std::filesystem::temp_directory_path() / "startup-report-test")
          .string());
  rclcpp::Node node("startup_report",
                    rclcpp::NodeOptions().parameter_overrides(params));
  auto config = ReadNodeOptions(node);
  config.livo.system.frontend.imu.enabled = true;
  LivoSystem session(config.livo.system);
  ros_detail::SensorDispatcher queue(
      config.livo.system.sensor_buffer, config.livo.system.stage_timing,
      ros_detail::MakeMeasurementCallback(session));
  const cv::Mat image(1, 1, CV_8UC3, cv::Scalar(1, 2, 3));
  for (int i = 0; i < 2001; ++i)
    ASSERT_TRUE(session.AddImu(
        {100 + i * .001, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  for (int i = 0; i < 9; ++i)
    ASSERT_TRUE(session.AddImage({100 + i * .03, image}));
  session.Finish();
  testing::internal::CaptureStderr();
  queue.LogSensorStats(session.GetSensorBufferCounts(),
                       session.GetStartupBufferStats());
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
  const auto config = ReadNodeOptions(node);
  LivoSystem system(config.livo.system);
  ros_detail::ProcessingEvents events;
  ros_detail::SensorDispatcher queue(
      config.livo.system.sensor_buffer, config.livo.system.stage_timing,
      ros_detail::MakeMeasurementCallback(system));
  int calls = 0;
  ros_detail::ProcessingCallbacks callbacks;
  callbacks.poll_outputs = [&] {
    if (++calls == 2) throw 47;
  };
  EXPECT_THROW(ros_detail::RunProcessing(queue, system, events, callbacks,
                                        /*steady_imu_timer=*/true),
               int);
  EXPECT_EQ(calls, 2);
  system.Finish();
}

TEST(Ros2NodeTest, BackgroundOutputFailureShutsDownItsContext) {
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init_options;
  init_options.auto_initialize_logging(false);
  context->init(0, nullptr, init_options);
  rclcpp::Node node("output_poll_failure",
                    rclcpp::NodeOptions().context(context));
  NodeOptions parameters;
  parameters.livo.system = test::Options(FrontendMode::kLidarOnly);
  LivoSystem system(parameters.livo.system);
  ros_detail::ProcessingEvents events;
  ros_detail::SensorDispatcher queue(
      parameters.livo.system.sensor_buffer, parameters.livo.system.stage_timing,
      ros_detail::MakeMeasurementCallback(system));
  LivoNode adapter(node, parameters, queue);
  int calls = 0;
  ros_test::ProcessingThread owner(
      queue, system, events, adapter, /*steady_imu_timer=*/true,
      /*global_output=*/false, [&] {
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
  EXPECT_THROW(queue.RethrowFailure(), std::runtime_error);
  EXPECT_THROW(ros_detail::DrainSensors(queue, system), std::runtime_error);
  EXPECT_THROW(system.Finish(), std::runtime_error);
  EXPECT_FALSE(system.IsFinished());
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
  const auto config = ReadNodeOptions(*node);
  LivoSystem session(config.livo.system);
  ros_detail::ProcessingEvents events;
  ros_detail::SensorDispatcher queue(
      config.livo.system.sensor_buffer, config.livo.system.stage_timing,
      ros_detail::MakeMeasurementCallback(session),
      [&] { events.Notify(ros_detail::ProcessingEvent::kSensorReady); });
  LivoNode mapper(*node, config, queue);
  ros_test::ProcessingThread owner(queue, session, events, mapper,
                                   /*steady_imu_timer=*/true);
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
  auto pub = peer->create_publisher<livox_ros_driver2::msg::CustomMsg>(
      "/p4_test/lidar", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(peer);
  executor.add_node(node);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (pub->get_subscription_count() == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(pub->get_subscription_count(), 1u);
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
    pub->publish(message);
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
  ASSERT_NO_THROW(ros_detail::DrainSensors(queue, session));
  testing::internal::CaptureStderr();
  session.Finish();
  queue.LogSensorStats(session.GetSensorBufferCounts(),
                       session.GetStartupBufferStats());
  const auto output = testing::internal::GetCapturedStderr();
  EXPECT_NE(output.find("lidar=3 imu=0 image=0"), std::string::npos);
}
}  // namespace livo_atlas::ros2

namespace livo_atlas::ros2 {
TEST(Ros2NodeTest, PublishesFromTheInjectedSystem) {
  auto params = test::Parameters(
      (std::filesystem::temp_directory_path() / "livo_atlas_tests/injected")
          .string());
  params.emplace_back("common.img_en", 0);
  params.emplace_back("preprocess.point_filter_num", 1);
  auto node = std::make_shared<rclcpp::Node>(
      "injected_runtime", rclcpp::NodeOptions().parameter_overrides(params));
  const auto config = ReadNodeOptions(*node);
  LivoSystem session(config.livo.system);
  ros_detail::SensorDispatcher queue(
      config.livo.system.sensor_buffer, config.livo.system.stage_timing,
      ros_detail::MakeMeasurementCallback(session));
  LivoNode adapter(*node, config, queue);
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
  const auto result = ros_test::PublishResults(adapter, session);
  ASSERT_EQ(ros_detail::ProcessSensors(queue, session, result).sync_status,
            SyncStatus::kReady);
  while (poses == 0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(poses, 1);
  session.Finish();
}

TEST(Ros2NodeTest, DrainsAConversionThatStartedBeforeStop) {
  rclcpp::Node node("conversion_at_stop");
  NodeOptions parameters;
  parameters.livo.system = test::Options(FrontendMode::kLidarOnly);
  const auto& options = parameters.livo.system;
  LivoSystem system(options);
  ros_detail::ProcessingEvents events;
  ros_detail::SensorDispatcher queue(
      options.sensor_buffer, options.stage_timing,
      ros_detail::MakeMeasurementCallback(system),
      [&] { events.Notify(ros_detail::ProcessingEvent::kSensorReady); });
  LivoNode adapter(node, parameters, queue);
  ros_test::ProcessingThread owner(queue, system, events, adapter,
                                   /*steady_imu_timer=*/true);

  std::promise<void> converting;
  auto entered = converting.get_future();
  std::promise<void> release;
  auto resume = release.get_future();
  auto callback = std::async(std::launch::async, [&] {
    ros_detail::ConvertAndEnqueue<LidarScan>(
        queue, ros_detail::Sensor::kLidar, [&](LidarScan* scan) {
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
  EXPECT_NO_THROW(ros_detail::DrainSensors(queue, system));
  queue.LogSensorStats(system.GetSensorBufferCounts(),
                       system.GetStartupBufferStats());
  const auto output = testing::internal::GetCapturedStderr();
  EXPECT_NE(output.find("lidar=1 imu=0 image=0"), std::string::npos);
  EXPECT_NE(output.find("livo_atlas update kind=lio"), std::string::npos);
  EXPECT_NE(output.find("ros_published=0"), std::string::npos);
  EXPECT_FALSE(queue.Add(test::Scan(100.25)));
  system.Finish();
}
}  // namespace livo_atlas::ros2

namespace livo_atlas::ros2::test_support {
namespace {

class GlobalNodeTest : public GlobalOutputTest {
 protected:
  void OpenNode() {
    NodeOptions parameters;
    auto options = ::livo_atlas::test::Options(FrontendMode::kLidarOnly);
    options.keyframes.enabled = options.submaps.enabled = true;
    options.keyframes.time_threshold = 0;
    options.submap_mode = SubmapMode::kOnline;
    directory_ = options.exporter.directory;
    parameters.livo.system = PrepareSystemOptions(options);
    parameters.livo.global_output = {true, true, "map"};
    system_ = std::make_unique<LivoSystem>(parameters.livo.system);
    queue_ = std::make_unique<ros_detail::SensorDispatcher>(
        parameters.livo.system.sensor_buffer,
        parameters.livo.system.stage_timing,
        ros_detail::MakeMeasurementCallback(*system_));
    mapper_ = std::make_unique<LivoNode>(*node_, parameters, *queue_);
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
        ros_test::PublishResults(*mapper_, *system_, /*global_output=*/true);
    const auto step = ros_detail::ProcessSensors(*queue_, *system_, result);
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
    mapper_.reset();
    if (system_) system_->Finish();
    system_.reset();
    std::filesystem::remove_all(directory_);
  }

  std::filesystem::path directory_;
  std::unique_ptr<LivoSystem> system_;
  std::unique_ptr<ros_detail::SensorDispatcher> queue_;
  std::unique_ptr<LivoNode> mapper_;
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
  // Withdraw the adapter while the observer remains alive to catch extra output.
  mapper_.reset();
  ros_detail::DrainSensors(*queue_, *system_);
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
