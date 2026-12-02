#ifndef LIVO_ATLAS_GAUSSIAN_GAUSSIAN_RENDER_DISPATCHER_H_
#define LIVO_ATLAS_GAUSSIAN_GAUSSIAN_RENDER_DISPATCHER_H_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "livo_atlas/core/gaussian_render_options.h"
#include "livo_atlas/gaussian/gaussian_render_snapshot.h"

namespace livo_atlas {

struct GaussianRenderDispatcherStats {
  std::uint64_t observed = 0;
  std::uint64_t submitted = 0;
  std::uint64_t coalesced = 0;
  std::uint64_t published = 0;
  std::uint64_t unavailable = 0;
  std::uint64_t failed = 0;
  std::uint64_t pending = 0;
  std::uint64_t in_flight = 0;
  std::uint64_t peak_pending = 0;
  std::uint64_t peak_in_flight = 0;
  std::uint64_t last_revision = 0;
  double max_worker_seconds = 0;
  bool finished = false;
  std::string error;
};

// Observe/Finish have a single owner. The publish runs serially outside the
// mutex; it must eventually return. true means native calls completed, never
// remote delivery. Finish joins before the publisher may be destroyed.
class GaussianRenderDispatcher {
 public:
  using PublishCallback = std::function<bool(const GaussianRenderSnapshot&)>;

  GaussianRenderDispatcher(GaussianRenderOptions options,
                           PublishCallback publish);
  ~GaussianRenderDispatcher();
  GaussianRenderDispatcher(const GaussianRenderDispatcher&) = delete;
  GaussianRenderDispatcher& operator=(const GaussianRenderDispatcher&) = delete;

  void Observe(const GaussianRenderSnapshot& source) noexcept;
  void Finish() noexcept;
  GaussianRenderDispatcherStats GetStats() const;

 private:
  void Run() noexcept;
  void Fail(const char* reason);
  void Queue(GaussianRenderSnapshot source, bool urgent);

  const GaussianRenderOptions options_;
  const PublishCallback publish_;
  const std::string producer_id_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  // Only the pending snapshot can retain the RGB payload.
  std::optional<GaussianRenderSnapshot> last_snapshot_header_;
  std::optional<GaussianRenderSnapshot> pending_snapshot_;
  std::weak_ptr<const GaussianRender> latest_render_;
  GaussianRenderDispatcherStats stats_;
  bool urgent_ = false;
  bool closing_ = false;
  std::thread thread_;
};

}  // namespace livo_atlas
#endif  // LIVO_ATLAS_GAUSSIAN_GAUSSIAN_RENDER_DISPATCHER_H_
