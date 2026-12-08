#ifndef LIVO_ATLAS_ROS_COMMON_SUBMAP_QUERIES_H_
#define LIVO_ATLAS_ROS_COMMON_SUBMAP_QUERIES_H_

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "livo_atlas/mapping/geometry_submap.h"
#include "livo_atlas/mapping/online_submap.h"
#include "livo_atlas/mapping/pose_snapshot.h"
#include "livo_atlas/sensor/extrinsics.h"

namespace livo_atlas {

struct MapView;

namespace ros_detail {

enum class SubmapQueryStatus : std::uint8_t {
  kPending = 0,
  kReady = 1,
  kBusy = 2,
  kExpired = 3,
  kNotFound = 4,
  kError = 5,
};

struct SubmapCloud {
  PoseFrontier frontier;
  OnlineSubmap membership;
  RigidTransform parent_from_submap;
  std::int64_t stamp_ns;
  std::uint32_t point_count;
  std::vector<std::uint8_t> bytes;
};

struct SubmapQueryResult {
  SubmapQueryStatus status;
  std::string message;
  std::shared_ptr<const SubmapCloud> cloud;
};

using SubmapRead = std::function<GeometrySubmap(std::shared_ptr<const MapView>,
                                                std::uint64_t)>;

SubmapRead MakeSubmapRead(GeometryOptions options);

// Service callbacks pin two published views and share completed responses.
// Only the worker thread opens keyframes or packs point clouds.
class SubmapQueries {
 public:
  explicit SubmapQueries(SubmapRead read);
  ~SubmapQueries();

  const std::string& producer_id() const;
  std::uint64_t AddView(std::shared_ptr<const MapView> view,
                        std::int64_t stamp_ns);
  SubmapQueryResult Request(const std::string& producer_id,
                            std::uint64_t view_id, std::uint64_t submap_id);

 private:
  struct View {
    std::uint64_t id;
    std::shared_ptr<const MapView> map;
    std::int64_t stamp_ns;
  };

  struct Query {
    std::uint64_t view_id;
    std::uint64_t submap_id;

    bool operator==(const Query& other) const {
      return view_id == other.view_id && submap_id == other.submap_id;
    }
  };

  struct CompletedQuery {
    Query query;
    SubmapQueryResult result;
  };

  const View* FindView(std::uint64_t id) const;
  void Run();

  const std::string producer_id_;
  SubmapRead read_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<View> views_;
  std::uint64_t next_view_id_ = 1;
  std::optional<Query> pending_;
  std::optional<CompletedQuery> completed_;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace ros_detail
}  // namespace livo_atlas

#endif  // LIVO_ATLAS_ROS_COMMON_SUBMAP_QUERIES_H_
