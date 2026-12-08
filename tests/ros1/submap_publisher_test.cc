#include "livo_atlas/ros1/submap_publisher.h"

#include <gtest/gtest.h>
#include <livo_atlas/SubmapList.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>

#include <chrono>
#include <cstdint>
#include <optional>
#include <thread>
#include <vector>

#include "ros_common/submap_fixture.h"

namespace livo_atlas::ros1 {
namespace {

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

class SubmapPublisherTest : public test::SubmapFixture {
 protected:
  void SetUp() override {
    server_.setCallbackQueue(&service_queue_);
    spinner_.start();
  }

  std::optional<SubmapList> ReadCatalog() {
    std::optional<SubmapList> catalog;
    const auto subscription = client_.subscribe<SubmapList>(
        "submap_list", 1,
        [&](const SubmapList::ConstPtr& message) { catalog = *message; });
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!catalog && std::chrono::steady_clock::now() < deadline) {
      ros::spinOnce();
      std::this_thread::sleep_for(1ms);
    }
    return catalog;
  }

  SubmapQuery::Response ReadSubmap(const SubmapList& catalog, std::uint64_t id,
                                   bool wait) {
    auto client = client_.serviceClient<SubmapQuery>("submap_query");
    SubmapQuery query;
    query.request.producer_id = catalog.producer_id;
    query.request.view_id = catalog.view_id;
    query.request.submap_id = id;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do {
      if (!client.call(query)) {
        ADD_FAILURE() << "Could not call submap_query";
        break;
      }
      if (!wait || query.response.status != SubmapQuery::Response::PENDING) {
        break;
      }
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return query.response;
  }

  ros::CallbackQueue service_queue_;
  ros::NodeHandle server_{"submap_publisher_test"};
  ros::NodeHandle client_{"submap_publisher_test"};
  ros::AsyncSpinner spinner_{1, &service_queue_};
};

TEST_F(SubmapPublisherTest, LateSubscriberReadsCatalogAndSubmap) {
  AppendFrame();
  SubmapPublisher publisher(server_, {}, "atlas/map");
  publisher.Publish(Capture());
  const auto catalog = ReadCatalog();
  ASSERT_TRUE(catalog);
  EXPECT_EQ(catalog->view_id, 1u);
  EXPECT_EQ(catalog->pose_version, 0u);
  EXPECT_EQ(catalog->frame_count, 1u);
  EXPECT_EQ(catalog->header.frame_id, "camera_init");
  ASSERT_EQ(catalog->submaps.size(), 1u);
  EXPECT_EQ(catalog->submaps[0].state, livo_atlas::SubmapEntry::SEALED);
  EXPECT_EQ(catalog->submaps[0].membership_revision, 2u);
  EXPECT_DOUBLE_EQ(catalog->submaps[0].parent_from_submap.translation.x, 2);
  EXPECT_DOUBLE_EQ(catalog->submaps[0].parent_from_submap.rotation.w, 1);

  const auto first = ReadSubmap(*catalog, 0, false);
  EXPECT_EQ(first.status, SubmapQuery::Response::PENDING);
  EXPECT_TRUE(first.cloud.data.empty());
  const auto response = ReadSubmap(*catalog, 0, true);
  ASSERT_EQ(response.status, SubmapQuery::Response::READY);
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
  SubmapPublisher publisher(server_, {}, "atlas/map");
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
  ASSERT_EQ(old.status, SubmapQuery::Response::READY);
  EXPECT_DOUBLE_EQ(old.submap.parent_from_submap.translation.x, 2);
  EXPECT_EQ(old.cloud.header.stamp, first->header.stamp);
  const auto current = ReadSubmap(*second, 0, true);
  ASSERT_EQ(current.status, SubmapQuery::Response::READY);
  EXPECT_DOUBLE_EQ(current.submap.parent_from_submap.translation.x, 12);
  EXPECT_EQ(current.parent_frame, "atlas/map");
  EXPECT_EQ(current.cloud.data, old.cloud.data);

  publisher.Publish(Capture(10));
  const auto expired = ReadSubmap(*first, 0, false);
  EXPECT_EQ(expired.status, SubmapQuery::Response::EXPIRED);
  EXPECT_EQ(expired.view_id, first->view_id);
  EXPECT_TRUE(expired.parent_frame.empty());
  EXPECT_TRUE(expired.cloud.data.empty());
}

}  // namespace
}  // namespace livo_atlas::ros1
