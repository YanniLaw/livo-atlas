#include "livo_atlas/ros_common/submap_queries.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ros_common/submap_fixture.h"

namespace livo_atlas::ros_detail {
namespace {

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;
using SubmapQueriesTest = test::SubmapFixture;
using Status = SubmapQueryStatus;

class ReadGate {
 public:
  void Wait() {
    started_.set_value();
    if (released_.wait_for(5s) != std::future_status::ready) {
      throw std::runtime_error("Read gate was not released");
    }
  }

  bool Started() {
    return started_.get_future().wait_for(5s) == std::future_status::ready;
  }

  void Release() { release_.set_value(); }

 private:
  std::promise<void> started_;
  std::promise<void> release_;
  std::future<void> released_ = release_.get_future();
};

SubmapQueryResult WaitForResult(SubmapQueries& queries, std::uint64_t view,
                                std::uint64_t submap) {
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  auto result = queries.Request(queries.producer_id(), view, submap);
  while (
      (result.status == Status::kPending || result.status == Status::kBusy) &&
      std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
    result = queries.Request(queries.producer_id(), view, submap);
  }
  return result;
}

float ReadFloat32(const std::uint8_t* bytes) {
  std::uint32_t bits = 0;
  for (int i = 0; i < 4; ++i) {
    bits |= std::uint32_t{bytes[i]} << (8 * i);
  }
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

TEST_F(SubmapQueriesTest, ReadsPinnedViewAndRetainsCompletedResultDuringWork) {
  AppendFrame();
  AppendFrame();
  ReadGate first_read;
  ReadGate second_read;
  auto read = MakeSubmapRead({});
  SubmapQueries queries(
      [&](std::shared_ptr<const MapView> view, std::uint64_t submap) {
        (submap == 0 ? first_read : second_read).Wait();
        return read(std::move(view), submap);
      });
  const auto& producer = queries.producer_id();
  EXPECT_EQ(producer.size(), 32u);
  EXPECT_EQ(producer.find_first_not_of("0123456789abcdef"), std::string::npos);
  const auto first = queries.AddView(Capture(), 123);
  EXPECT_EQ(first, 1u);
  EXPECT_EQ(queries.Request(producer, first, 9).status, Status::kNotFound);
  EXPECT_EQ(queries.Request(producer, first, 0).status, Status::kPending);
  EXPECT_TRUE(first_read.Started());
  EXPECT_EQ(queries.Request(producer, first, 0).status, Status::kPending);
  EXPECT_EQ(queries.Request(producer, first, 1).status, Status::kBusy);
  AppendFrame();
  const auto second = queries.AddView(Capture(), 456);
  first_read.Release();
  const auto result = WaitForResult(queries, first, 0);
  ASSERT_EQ(result.status, Status::kReady);
  ASSERT_TRUE(result.cloud);
  EXPECT_EQ(result.cloud->frontier.version, 0u);
  EXPECT_EQ(result.cloud->frontier.frame_count, 2u);
  EXPECT_EQ(result.cloud->membership.primary.keyframe_ids,
            (std::vector<std::uint64_t>{0}));
  EXPECT_EQ(result.cloud->stamp_ns, 123);

  EXPECT_EQ(queries.Request(producer, second, 1).status, Status::kPending);
  EXPECT_TRUE(second_read.Started());
  EXPECT_EQ(queries.Request(producer, first, 0).cloud, result.cloud);
  const auto third = queries.AddView(Capture(10), 789);
  EXPECT_EQ(third, 3u);
  EXPECT_EQ(queries.Request(producer, first, 0).status, Status::kExpired);
  second_read.Release();
  EXPECT_EQ(WaitForResult(queries, second, 1).status, Status::kReady);

  SubmapQueries restarted(MakeSubmapRead({}));
  EXPECT_NE(restarted.producer_id(), producer);
  const auto after_restart = restarted.AddView(Capture(), 1);
  EXPECT_EQ(restarted.Request(producer, after_restart, 0).status,
            Status::kExpired);
}

TEST_F(SubmapQueriesTest, ReadFailureDoesNotPoisonOtherSubmaps) {
  AppendFrame();
  AppendFrame();
  AppendFrame();
  auto read = MakeSubmapRead({});
  SubmapQueries queries(
      [&](std::shared_ptr<const MapView> view, std::uint64_t submap) {
        if (submap == 0) throw std::runtime_error("Missing cloud");
        if (submap == 1)
          throw std::runtime_error("Geometry voxel limit exceeded");
        return read(std::move(view), submap);
      });
  const auto view = queries.AddView(Capture(), 1);
  for (const auto id : {0u, 1u}) {
    const auto result = WaitForResult(queries, view, id);
    EXPECT_EQ(result.status, Status::kError);
    EXPECT_FALSE(result.message.empty());
    EXPECT_FALSE(result.cloud);
  }
  EXPECT_EQ(WaitForResult(queries, view, 2).status, Status::kReady);
}

TEST_F(SubmapQueriesTest, PacksSubmapInLocalFrame) {
  AppendFrame();
  std::atomic<int> reads{0};
  auto read = MakeSubmapRead({});
  SubmapQueries queries(
      [&](std::shared_ptr<const MapView> view, std::uint64_t submap) {
        ++reads;
        return read(std::move(view), submap);
      });
  const auto view = queries.AddView(Capture(10), 123);
  auto result = WaitForResult(queries, view, 0);
  ASSERT_EQ(result.status, Status::kReady);
  ASSERT_TRUE(result.cloud);
  EXPECT_EQ(result.cloud->point_count, 1u);
  EXPECT_DOUBLE_EQ(result.cloud->parent_from_submap.translation.x(), 12);
  ASSERT_EQ(result.cloud->bytes.size(), 16u);
  for (int i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(ReadFloat32(result.cloud->bytes.data() + 4 * i), i + 1);
  }
  EXPECT_EQ(queries.Request(queries.producer_id(), view, 0).cloud,
            result.cloud);
  EXPECT_EQ(reads.load(), 1);
}

TEST_F(SubmapQueriesTest, CompletedReadIsDiscardedAfterItsViewExpires) {
  AppendFrame();
  ReadGate gate;
  auto read = MakeSubmapRead({});
  const auto old_view = Capture();
  SubmapQueries queries(
      [&](std::shared_ptr<const MapView> view, std::uint64_t submap) {
        if (view == old_view) gate.Wait();
        return read(std::move(view), submap);
      });
  const auto first = queries.AddView(old_view, 1);
  EXPECT_EQ(queries.Request(queries.producer_id(), first, 0).status,
            Status::kPending);
  EXPECT_TRUE(gate.Started());
  queries.AddView(Capture(), 2);
  const auto latest = queries.AddView(Capture(10), 3);
  EXPECT_EQ(queries.Request(queries.producer_id(), first, 0).status,
            Status::kExpired);
  EXPECT_EQ(queries.Request(queries.producer_id(), latest, 0).status,
            Status::kBusy);
  gate.Release();
  EXPECT_EQ(WaitForResult(queries, latest, 0).status, Status::kReady);
}

TEST_F(SubmapQueriesTest, DestructionWaitsForActiveRead) {
  AppendFrame();
  ReadGate gate;
  auto read = MakeSubmapRead({});
  auto queries = std::make_unique<SubmapQueries>(
      [&](std::shared_ptr<const MapView> view, std::uint64_t submap) {
        gate.Wait();
        return read(std::move(view), submap);
      });
  const auto view = queries->AddView(Capture(), 123);
  EXPECT_EQ(queries->Request(queries->producer_id(), view, 0).status,
            Status::kPending);
  EXPECT_TRUE(gate.Started());
  auto destroyed =
      std::async(std::launch::async,
                 [queries = std::move(queries)]() mutable { queries.reset(); });
  EXPECT_EQ(destroyed.wait_for(10ms), std::future_status::timeout);
  gate.Release();
  EXPECT_EQ(destroyed.wait_for(5s), std::future_status::ready);
}

}  // namespace
}  // namespace livo_atlas::ros_detail
