#include "livo_atlas/ros_common/submap_queries.h"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <utility>

#include "livo_atlas/common/producer_id.h"
#include "livo_atlas/core/map_view.h"
#include "livo_atlas/ros_common/geometry_messages.h"

namespace livo_atlas::ros_detail {
namespace {

constexpr int kMaxQueryVoxels = 100000;

std::shared_ptr<const SubmapCloud> PackCloud(const PoseFrontier& frontier,
                                             GeometrySubmap submap,
                                             std::int64_t stamp_ns) {
  if (!submap.data) throw std::runtime_error("Submap reader returned no cloud");
  const auto& voxels = submap.data->voxels;
  auto cloud = std::make_shared<SubmapCloud>();
  cloud->frontier = frontier;
  cloud->membership = std::move(submap.membership);
  cloud->parent_from_submap = submap.parent_from_submap;
  cloud->stamp_ns = stamp_ns;
  cloud->point_count = static_cast<std::uint32_t>(voxels.size());
  cloud->bytes.resize(voxels.size() * kXyziPointStep);
  for (std::size_t i = 0; i < voxels.size(); ++i) {
    const auto& voxel = voxels[i];
    auto* bytes = cloud->bytes.data() + kXyziPointStep * i;
    StoreFloat32(voxel.centroid.x(), bytes);
    StoreFloat32(voxel.centroid.y(), bytes + 4);
    StoreFloat32(voxel.centroid.z(), bytes + 8);
    StoreFloat32(voxel.mean_intensity, bytes + 12);
  }
  return cloud;
}

}  // namespace

SubmapRead MakeSubmapRead(GeometryOptions options) {
  options.max_voxels_per_submap =
      std::min(options.max_voxels_per_submap, kMaxQueryVoxels);
  return [options, cached_view = std::weak_ptr<const MapView>(),
          reader = std::shared_ptr<MapReader>()](
             std::shared_ptr<const MapView> view, std::uint64_t id) mutable {
    if (cached_view.lock() != view) {
      reader = std::make_shared<MapReader>(view, options);
      cached_view = view;
    }
    return reader->ReadSubmap(id);
  };
}

SubmapQueries::SubmapQueries(SubmapRead read)
    : producer_id_(ProducerId()),
      read_(std::move(read)),
      worker_(&SubmapQueries::Run, this) {}

SubmapQueries::~SubmapQueries() {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  ready_.notify_one();
  worker_.join();
}

const std::string& SubmapQueries::producer_id() const { return producer_id_; }

std::uint64_t SubmapQueries::AddView(std::shared_ptr<const MapView> view,
                                     std::int64_t stamp_ns) {
  std::shared_ptr<const MapView> expired_view;
  std::shared_ptr<const SubmapCloud> expired_result;
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto id = next_view_id_;
  views_.push_back({id, std::move(view), stamp_ns});
  ++next_view_id_;
  if (views_.size() > 2) {
    if (completed_ && completed_->query.view_id == views_.front().id) {
      expired_result = std::move(completed_->result.cloud);
      completed_.reset();
    }
    expired_view = std::move(views_.front().map);
    views_.pop_front();
  }
  return id;
}

SubmapQueryResult SubmapQueries::Request(const std::string& producer_id,
                                         std::uint64_t view_id,
                                         std::uint64_t submap_id) {
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto* view = FindView(view_id);
  if (producer_id != producer_id_ || !view) {
    return {SubmapQueryStatus::kExpired, "Submap view expired", nullptr};
  }
  if (submap_id >= view->map->submaps.size()) {
    return {SubmapQueryStatus::kNotFound, "Unknown submap ID", nullptr};
  }
  const Query query{view_id, submap_id};
  if (completed_ && completed_->query == query) return completed_->result;
  if (pending_) {
    return *pending_ == query
               ? SubmapQueryResult{SubmapQueryStatus::kPending, "", nullptr}
               : SubmapQueryResult{SubmapQueryStatus::kBusy, "", nullptr};
  }
  pending_ = query;
  ready_.notify_one();
  return {SubmapQueryStatus::kPending, "", nullptr};
}

const SubmapQueries::View* SubmapQueries::FindView(std::uint64_t id) const {
  for (const auto& view : views_) {
    if (view.id == id) return &view;
  }
  return nullptr;
}

void SubmapQueries::Run() {
  while (true) {
    View view;
    Query query;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      ready_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
      if (stopping_) return;
      query = *pending_;
      const auto* match = FindView(query.view_id);
      if (!match) {
        pending_.reset();
        continue;
      }
      view = *match;
    }

    std::optional<CompletedQuery> completed;
    try {
      auto cloud = PackCloud(view.map->poses->frontier(),
                             read_(view.map, query.submap_id), view.stamp_ns);
      completed = CompletedQuery{
          query, {SubmapQueryStatus::kReady, "", std::move(cloud)}};
    } catch (const std::exception& error) {
      completed =
          CompletedQuery{query,
                         {SubmapQueryStatus::kError,
                          std::string(error.what()).substr(0, 1024), nullptr}};
    } catch (...) {
      completed = CompletedQuery{
          query, {SubmapQueryStatus::kError, "Submap read failed", nullptr}};
    }

    const std::lock_guard<std::mutex> lock(mutex_);
    if (!stopping_ && FindView(query.view_id)) {
      completed_.swap(completed);
    }
    pending_.reset();
  }
}

}  // namespace livo_atlas::ros_detail
