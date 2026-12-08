#include "livo_atlas/ros2/submap_publisher.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <vector>

#include "ros_common/submap_fixture.h"

namespace livo_atlas::ros2 {
namespace {

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;
using Catalog = msg::SubmapList;
using Service = srv::SubmapQuery;

class SubmapPublisherTest : public test::SubmapFixture {
 protected:
  void SetUp() override { executor_.add_node(node_); }

  std::optional<Catalog> ReadCatalog() {
    std::optional<Catalog> catalog;
    const auto subscription = node_->create_subscription<Catalog>(
        "submap_list", rclcpp::QoS(1).reliable().transient_local(),
        [&](Catalog::ConstSharedPtr message) { catalog = *message; });
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!catalog && std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      std::this_thread::sleep_for(1ms);
    }
    return catalog;
  }

  Service::Response ReadSubmap(const Catalog& catalog, std::uint64_t id,
                               bool wait) {
    auto client = node_->create_client<Service>("submap_query");
    if (!client->wait_for_service(5s)) {
      ADD_FAILURE() << "submap_query is unavailable";
      return Service::Response();
    }
    auto request = std::make_shared<Service::Request>();
    request->producer_id = catalog.producer_id;
    request->view_id = catalog.view_id;
    request->submap_id = id;
    Service::Response response;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do {
      auto future = client->async_send_request(request);
      if (executor_.spin_until_future_complete(future, 5s) !=
          rclcpp::FutureReturnCode::SUCCESS) {
        ADD_FAILURE() << "submap_query did not respond";
        break;
      }
      response = *future.get();
      if (!wait || response.status != Service::Response::PENDING) break;
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return response;
  }

  const rclcpp::Node::SharedPtr node_ =
      std::make_shared<rclcpp::Node>("submap_publisher_test", "submap_test");
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(SubmapPublisherTest, LateSubscriberReadsCatalogAndSubmap) {
  AppendFrame();
  SubmapPublisher publisher(*node_, {}, "atlas/map");
  publisher.Publish(Capture());
  const auto catalog = ReadCatalog();
  ASSERT_TRUE(catalog);
  EXPECT_EQ(catalog->view_id, 1u);
  EXPECT_EQ(catalog->pose_version, 0u);
  EXPECT_EQ(catalog->frame_count, 1u);
  EXPECT_EQ(catalog->header.frame_id, "camera_init");
  ASSERT_EQ(catalog->submaps.size(), 1u);
  EXPECT_EQ(catalog->submaps[0].state, msg::SubmapEntry::SEALED);
  EXPECT_EQ(catalog->submaps[0].membership_revision, 2u);
  EXPECT_DOUBLE_EQ(catalog->submaps[0].parent_from_submap.translation.x, 2);
  EXPECT_DOUBLE_EQ(catalog->submaps[0].parent_from_submap.rotation.w, 1);

  const auto first = ReadSubmap(*catalog, 0, false);
  EXPECT_EQ(first.status, Service::Response::PENDING);
  EXPECT_TRUE(first.cloud.data.empty());
  const auto response = ReadSubmap(*catalog, 0, true);
  ASSERT_EQ(response.status, Service::Response::READY);
  EXPECT_EQ(response.producer_id, catalog->producer_id);
  EXPECT_EQ(response.view_id, catalog->view_id);
  EXPECT_EQ(response.pose_version, catalog->pose_version);
  EXPECT_EQ(response.frame_count, catalog->frame_count);
  EXPECT_EQ(response.parent_frame, catalog->header.frame_id);
  EXPECT_EQ(response.cloud.header.stamp, catalog->header.stamp);
  EXPECT_EQ(response.cloud.header.frame_id, "submap_0");
  EXPECT_EQ(response.cloud.point_step, 16u);
  EXPECT_EQ(response.cloud.row_step, 16u);
  ASSERT_EQ(response.cloud.fields.size(), 4u);
  EXPECT_EQ(response.cloud.fields[3].name, "intensity");
  EXPECT_EQ(response.cloud.data,
            (std::vector<std::uint8_t>{0, 0, 128, 63, 0, 0, 0, 64, 0, 0, 64, 64,
                                       0, 0, 128, 64}));
}

TEST_F(SubmapPublisherTest, OldRequestKeepsItsTransform) {
  AppendFrame();
  SubmapPublisher publisher(*node_, {}, "atlas/map");
  publisher.Publish(Capture());
  const auto first = ReadCatalog();
  ASSERT_TRUE(first);
  AppendFrame();
  publisher.Publish(Capture(10));
  const auto second = ReadCatalog();
  ASSERT_TRUE(second);
  EXPECT_EQ(second->producer_id, first->producer_id);
  EXPECT_EQ(second->view_id, 2u);
  EXPECT_EQ(second->pose_version, 1u);
  EXPECT_EQ(second->frame_count, 2u);
  EXPECT_EQ(second->header.frame_id, "atlas/map");

  const auto old = ReadSubmap(*first, 0, true);
  ASSERT_EQ(old.status, Service::Response::READY);
  EXPECT_DOUBLE_EQ(old.submap.parent_from_submap.translation.x, 2);
  EXPECT_EQ(old.cloud.header.stamp, first->header.stamp);
  const auto current = ReadSubmap(*second, 0, true);
  ASSERT_EQ(current.status, Service::Response::READY);
  EXPECT_DOUBLE_EQ(current.submap.parent_from_submap.translation.x, 12);
  EXPECT_EQ(current.parent_frame, "atlas/map");
  EXPECT_EQ(current.cloud.data, old.cloud.data);

  publisher.Publish(Capture(10));
  const auto expired = ReadSubmap(*first, 0, false);
  EXPECT_EQ(expired.status, Service::Response::EXPIRED);
  EXPECT_EQ(expired.view_id, first->view_id);
  EXPECT_TRUE(expired.parent_frame.empty());
  EXPECT_TRUE(expired.cloud.data.empty());
}

}  // namespace
}  // namespace livo_atlas::ros2
