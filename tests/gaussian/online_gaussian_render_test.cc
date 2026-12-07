#include <gtest/gtest.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/fixtures.h"
#include "gaussian/submap_delta_fixtures.h"
#include "gaussian/submap_peer.h"
#include "livo_atlas/core/livo_system.h"
#include "livo_atlas/gaussian/online_gaussian_mapper.h"
#include "livo_atlas/gaussian/wire_protocol.h"

namespace {
std::atomic<bool> fail_joint_publication{false};
std::atomic<bool> hold_joint_publication{false};
std::atomic<bool> joint_publication_waiting{false};
std::atomic<bool> hold_preview_publication{false};
std::atomic<bool> preview_publication_waiting{false};
}  // namespace

// Exercise a real local publication failure without modifying the GPU worker.
extern "C" int rename(const char* from, const char* to) noexcept {
  const std::string name(from);
  if (hold_joint_publication && name.find("joint-render-") !=
                                    std::string::npos &&
      name.find(".tmp.json") != std::string::npos) {
    joint_publication_waiting = true;
    while (hold_joint_publication) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  if (fail_joint_publication && name.find("joint-render-") !=
                                    std::string::npos &&
      name.find(".tmp.json") != std::string::npos) {
    errno = EIO;
    return -1;
  }
  if (hold_preview_publication && name.find("/preview-") != std::string::npos &&
      name.find(".tmp.json") != std::string::npos) {
    preview_publication_waiting = true;
    while (hold_preview_publication) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  return static_cast<int>(syscall(SYS_rename, from, to));
}

namespace livo_atlas {

// Hold the real mailbox at the owner dispatch boundary. This reproduces a
// worker briefly owning the mutex without depending on thread scheduling.
class OnlineGaussianMapperTestPeer {
 public:
  static bool PollWithMailboxContention(
      OnlineGaussianMapper& mapper, bool synchronized,
      const std::function<void()>& after_receive) {
    std::optional<OnlineGaussianMapper::Reply> reply;
    {
      std::lock_guard<std::mutex> lock(mapper.mutex_);
      if (mapper.reply_) {
        reply = std::move(mapper.reply_);
        mapper.reply_.reset();
      }
    }
    if (reply) {
      mapper.condition_.notify_one();
      mapper.HandleReply(std::move(*reply));
    }
    after_receive();
    const bool boundary =
        !mapper.busy_ && !mapper.submap_work_ && !mapper.unsaved_ &&
        !mapper.map_to_ack_ &&
        mapper.render_pending_ && mapper.render_attempts_ == 2 &&
        ((mapper.acknowledged_map_sequence_ == mapper.map_index_.sequence()) ==
         synchronized);
    if (!boundary) {
      // Consume at most one reply before checking admission. A second Poll
      // could accept a late acknowledgement and queue a render unobserved.
      mapper.Dispatch();
      return false;
    }
    std::promise<void> locked;
    std::promise<void> release;
    auto released = release.get_future();
    std::thread holder([&] {
      std::lock_guard<std::mutex> lock(mapper.mutex_);
      locked.set_value();
      released.wait();
    });
    locked.get_future().wait();
    mapper.Poll();
    release.set_value();
    holder.join();
    EXPECT_FALSE(mapper.submap_work_.has_value())
        << "Mailbox contention reserved content during the render turn";
    return true;
  }

  static bool HasReply(OnlineGaussianMapper& mapper) {
    std::lock_guard<std::mutex> lock(mapper.mutex_);
    return mapper.reply_.has_value();
  }

  static void ExpireFreeCameraInterval(OnlineGaussianMapper& mapper) {
    mapper.free_camera_dispatched_at_ = {};
  }
};

namespace {
namespace fs = std::filesystem;
using namespace std::chrono_literals;

using test::SubmapPeer;
using test::Text;

class OnlineGaussianRenderTest : public testing::Test {
 protected:
  virtual bool UsesFreeCamera() const { return false; }

  void SetUp() override {
    root_ = fs::temp_directory_path() /
            ("gs-map-" + std::to_string(getpid()) + "-" +
             std::to_string(
                 std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(root_);
    auto options = test::Options(FrontendMode::kLidarOnly);
    options.exporter.directory = root_ / "dataset";
    options.keyframes.enabled = options.submaps.enabled = true;
    options.submap_mode = SubmapMode::kOnline;
    system_ = std::make_unique<LivoSystem>(options);
    options_.enabled = options_.persist_submaps = true;
    options_.socket_path = root_ / "peer.sock";
    options_.output_directory = root_ / "output";
    options_.joint_render_enabled = !UsesFreeCamera();
    options_.free_camera_enabled = UsesFreeCamera();
    options_.joint_render_interval = 100ms;
    options_.joint_render_timeout = 1s;
    options_.shutdown_timeout = 2s;
    options_.job_timeout = 5s;
    options_.connect_timeout = 2s;
    peer_ = std::make_unique<SubmapPeer>(options_.socket_path);
    mapper_ = std::make_unique<OnlineGaussianMapper>(
        *system_, CameraConfig{"Pinhole", 8, 6, 1, 4, 4, 3.5, 2.5, {}},
        options_);
  }

  void TearDown() override {
    fail_joint_publication = false;
    hold_joint_publication = joint_publication_waiting = false;
    hold_preview_publication = preview_publication_waiting = false;
    if (peer_) peer_->hold_free_camera = false;
    if (peer_)
      peer_->hold_candidate = peer_->hold_commit = peer_->hold_checkpoint =
          peer_->hold_map_ack = peer_->hold_map_reply = peer_->hold_empty =
              peer_->hold_render = false;
    mapper_.reset();
    peer_.reset();
    system_.reset();
    fs::remove_all(root_);
  }

  std::shared_ptr<Keyframe> Frame(std::uint64_t id, bool image = true) {
    auto frame = std::make_shared<Keyframe>();
    frame->id = id;
    frame->timestamp = frame->cloud_timestamp = 100 + id;
    frame->image_timestamp = 100 + id;
    frame->camera_from_odom = RigidTransform{};
    if (rounded_camera_) frame->camera_from_odom->rotation(0, 0) += 2e-6;
    if (image) frame->image = cv::Mat(6, 8, CV_8UC3, cv::Scalar(10, 20, 30));
    PointCloud::Ptr cloud(new PointCloud);
    Point point{};
    point.z = 4;
    cloud->push_back(point);
    frame->cloud = cloud;
    return frame;
  }

  void Append(bool new_group = false, bool image = true) {
    const auto id = poses_->frame_count;
    auto next = std::make_shared<PoseSnapshot>(*poses_);
    next->poses.push_back({id, {}});
    ++next->frame_count;

    std::vector<OnlineSubmap> revisions;
    if (groups_.empty() || new_group) {
      if (!groups_.empty()) {
        auto& previous = groups_.back();
        previous.state = OnlineSubmapState::kSealed;
        ++previous.membership_revision;
        revisions.push_back(previous);
      }
      OnlineSubmap group;
      group.primary = {groups_.size(), id, {id}};
      groups_.push_back(group);
    } else {
      groups_.back().primary.keyframe_ids.push_back(id);
      ++groups_.back().membership_revision;
    }
    revisions.push_back(groups_.back());
    poses_ = next;
    mapper_->ObserveDelta(
        test::MakeAppendDelta(*poses_, std::move(revisions), Frame(id, image)));
  }

  void Correct(bool deform = false, std::uint64_t member = 0) {
    auto next = std::make_shared<PoseSnapshot>(*poses_);
    next->base_version = next->version;
    ++next->version;
    next->optimized_frame_count = next->frame_count;
    next->parent_frame = PoseFrame::kMap;
    for (auto& pose : next->poses) pose.map_from_body.translation.y() += 1;
    if (deform) next->poses.at(member).map_from_body.translation.x() += .1;
    poses_ = next;
    mapper_->ObserveDelta(test::MakePoseDelta(poses_));
  }

  bool Wait(const std::function<bool()>& predicate, bool poll = true) {
    const auto deadline = std::chrono::steady_clock::now() + 8s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (poll) mapper_->Poll();
      if (predicate()) return true;
      if (mapper_->GetStats().failed) {
        ADD_FAILURE() << mapper_->GetStats().error
                      << " peer=" << (peer_ ? peer_->Error() : "real worker");
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    ADD_FAILURE() << "Timeout; peer="
                  << (peer_ ? peer_->Error() : "real worker");
    return false;
  }

  GaussianSubmapEntry Entry(std::size_t id) {
    return mapper_->GetMapSnapshot()->entries.at(id);
  }

  void Confirm() {
    ASSERT_TRUE(Wait([&] { return mapper_->GetStats().accepted > accepted_; }));
    accepted_ = mapper_->GetStats().accepted;
  }

  void CheckRenderTurnWithMailboxContention(bool synchronized) {
    peer_->hold_commit = true;
    peer_->hold_render = true;
    Append();
    ASSERT_TRUE(Wait([&] { return peer_->decisions == 1; }));
    Append();
    peer_->hold_commit = false;
    Confirm();
    peer_->hold_commit = true;
    ASSERT_TRUE(Wait([&] { return peer_->decisions == 2; }));
    const int acknowledged = peer_->acknowledgements;
    peer_->hold_map_reply = synchronized;
    Append();
    peer_->hold_commit = false;

    bool contended = false;
    bool released_ack = false;
    const auto after_receive = [&] {
      if (!synchronized || released_ack ||
          peer_->acknowledgements == acknowledged)
        return;
      // Put the reply strictly after this owner's mailbox sample. A second
      // receive in the same test step would bypass the admission boundary.
      peer_->hold_map_reply = false;
      released_ack = true;
      const auto deadline = std::chrono::steady_clock::now() + 8s;
      while (!OnlineGaussianMapperTestPeer::HasReply(*mapper_) &&
             std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(1ms);
      EXPECT_TRUE(OnlineGaussianMapperTestPeer::HasReply(*mapper_));
    };
    const auto deadline = std::chrono::steady_clock::now() + 8s;
    while (!contended && std::chrono::steady_clock::now() < deadline) {
      contended = OnlineGaussianMapperTestPeer::PollWithMailboxContention(
          *mapper_, synchronized, after_receive);
      if (!contended && mapper_->GetRenderStats().submitted) {
        ADD_FAILURE() << "Render bypassed the controlled admission boundary";
        break;
      }
      if (!contended) std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(contended);
    ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
    EXPECT_EQ(peer_->views, 2) << testing::PrintToString(peer_->Events());
    peer_->hold_render = false;
    ASSERT_TRUE(Wait([&] { return peer_->views == 3; }));
    ASSERT_TRUE(Wait([&] { return mapper_->GetStats().accepted == 3; }));
    EXPECT_EQ(mapper_->GetStats().failed, 0u);
  }

  void RestartWithShortShutdown() {
    options_.shutdown_timeout = 5ms;
    options_.joint_render_timeout = 5s;
    RestartMapper();
  }

  void RestartMapper(bool no_spatial = false, bool omit_metadata = false) {
    mapper_->Finish();
    mapper_.reset();
    peer_.reset();
    fs::remove_all(options_.output_directory);
    peer_ = std::make_unique<SubmapPeer>(options_.socket_path);
    peer_->no_spatial_capability = no_spatial;
    peer_->omit_spatial_metadata = omit_metadata;
    mapper_ = std::make_unique<OnlineGaussianMapper>(
        *system_, CameraConfig{"Pinhole", 8, 6, 1, 4, 4, 3.5, 2.5, {}},
        options_);
  }

  fs::path root_;
  OnlineGaussianOptions options_;
  std::unique_ptr<LivoSystem> system_;
  std::unique_ptr<SubmapPeer> peer_;
  std::unique_ptr<OnlineGaussianMapper> mapper_;
  std::shared_ptr<const PoseSnapshot> poses_ = std::make_shared<PoseSnapshot>();
  std::vector<OnlineSubmap> groups_;
  std::uint64_t accepted_ = 0;
  bool rounded_camera_ = false;
};

TEST_F(OnlineGaussianRenderTest, SnapshotWithdrawsOnChangeAndStopsTerminally) {
  EXPECT_EQ(mapper_->GetRenderSnapshot().status,
            GaussianRenderStatus::kWaiting);
  Append();
  ASSERT_TRUE(Wait([&] { return bool(mapper_->GetLatestRender()); }));
  const auto ready = mapper_->GetRenderSnapshot();
  ASSERT_EQ(ready.status, GaussianRenderStatus::kReady);
  EXPECT_EQ(ready.render, mapper_->GetLatestRender());
  EXPECT_EQ(ready.map_sequence, mapper_->GetMapSnapshot()->map_sequence);
  peer_->hold_render = true;
  Append();
  const auto changed = mapper_->GetRenderSnapshot();
  EXPECT_EQ(changed.status, GaussianRenderStatus::kInvalidated);
  EXPECT_FALSE(changed.render);
  EXPECT_GT(changed.map_sequence, ready.map_sequence);
  peer_->hold_render = false;
  mapper_->Finish();
  const auto stopped = mapper_->GetRenderSnapshot();
  EXPECT_EQ(stopped.status, GaussianRenderStatus::kStopped);
  EXPECT_FALSE(stopped.render);
  EXPECT_EQ(stopped.session_id, ready.session_id);
}

TEST_F(OnlineGaussianRenderTest, SpatialMetadataWaitsForConfirmedDecision) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  peer_->hold_commit = true;
  Append();
  ASSERT_TRUE(Wait([&] { return peer_->decisions == 1; }));
  EXPECT_FALSE(Entry(0).render_metadata);
  peer_->hold_commit = false;
  Confirm();
  ASSERT_TRUE(Entry(0).render_metadata);
  EXPECT_EQ(Entry(0).render_metadata->content, *Entry(0).content);
  EXPECT_EQ(Entry(0).render_metadata->camera.keyframe_id, 0u);
  Append();
  Confirm();
  const auto before = Entry(0).render_metadata;
  Correct();
  ASSERT_TRUE(Wait([&] { return mapper_->GetStats().rebinds >= 1; }));
  EXPECT_EQ(Entry(0).render_metadata, before);
}

TEST_F(OnlineGaussianRenderTest, SpatialCapabilityCannotFallBackToTemporal) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper(true);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_EQ(mapper_->GetRenderSnapshot().status,
            GaussianRenderStatus::kError);
  mapper_->Finish();
  EXPECT_EQ(mapper_->GetRenderSnapshot().status,
            GaussianRenderStatus::kStopped);
  EXPECT_NE(mapper_->GetStats().error.find("joint_render_spatial_v1"),
            std::string::npos);
}

TEST_F(OnlineGaussianRenderTest, SpatialCandidateRequiresMetadata) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper(false, true);
  Append();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_FALSE(Entry(0).content);
  EXPECT_FALSE(Entry(0).render_metadata);
}

TEST_F(OnlineGaussianRenderTest, AlteredReuseMetadataFailsBeforeAccept) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  Append();
  Confirm();
  const auto commits = peer_->commits.load();
  peer_->alter_reuse_metadata = true;
  Correct();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_EQ(peer_->commits, commits);
}


TEST_F(OnlineGaussianRenderTest, SpatialViewCameraMustMatchSentFocal) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  peer_->alter_candidate_focal = true;
  Append();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_EQ(peer_->commits, 0);
  EXPECT_FALSE(Entry(0).content);
}

TEST_F(OnlineGaussianRenderTest, SpatialViewCameraMustMatchSentTime) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  peer_->alter_candidate_time = true;
  Append();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_EQ(peer_->commits, 0);
  EXPECT_FALSE(Entry(0).content);
}

TEST_F(OnlineGaussianRenderTest, SpatialViewCameraMustMatchSentExtrinsic) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  peer_->alter_candidate_extrinsic = true;
  Append();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_EQ(peer_->commits, 0);
  EXPECT_FALSE(Entry(0).content);
}

TEST_F(OnlineGaussianRenderTest, SpatialRebuildKeepsRetainedCamera) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  Append();
  Confirm();
  Append();
  Confirm();
  const auto commits = peer_->commits.load();
  peer_->alter_rebuild_camera = true;
  Correct(true, 1);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_EQ(peer_->commits, commits);
}

TEST_F(OnlineGaussianRenderTest, AcceptsCurrentOwnedResultThenInvalidates) {
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().accepted == 1; }));
  const auto first = mapper_->GetLatestRender();
  ASSERT_TRUE(first);
  EXPECT_EQ(first, mapper_->GetLatestRender());
  EXPECT_EQ(first->request.query_keyframe_id, 0u);
  EXPECT_EQ(first->request.blocks.size(), 1u);
  const auto trained = mapper_->GetStats().accepted;
  Append();
  EXPECT_FALSE(mapper_->GetLatestRender());
  ASSERT_TRUE(Wait([&] {
    return mapper_->GetStats().accepted > trained;
  }));
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().accepted >= 2; }));
  EXPECT_EQ(mapper_->GetLatestRender()->request.query_keyframe_id, 1u);
  Correct();
  EXPECT_FALSE(mapper_->GetLatestRender());
  mapper_->Finish();
  EXPECT_FALSE(mapper_->GetLatestRender());
  EXPECT_FALSE(mapper_->GetStats().incomplete_shutdown);
}

TEST_F(OnlineGaussianRenderTest, StaleInflightResultCannotBeRelabeled) {
  peer_->hold_render = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
  Append();
  Correct();
  peer_->hold_render = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().stale == 1; }));
  EXPECT_FALSE(mapper_->GetLatestRender());
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().accepted >= 1; }));
  ASSERT_TRUE(mapper_->GetLatestRender());
  EXPECT_EQ(mapper_->GetLatestRender()->request.pose_version, 1u);
  EXPECT_EQ(mapper_->GetLatestRender()->request.frame_count, 2u);
}

TEST_F(OnlineGaussianRenderTest, StaleSpatialResultCannotBeRelabeled) {
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  RestartMapper();
  peer_->hold_render = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
  Append();
  Correct();
  peer_->hold_render = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().stale == 1; }));
  EXPECT_FALSE(mapper_->GetLatestRender());
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().accepted >= 1; }));
  ASSERT_TRUE(mapper_->GetLatestRender());
  EXPECT_EQ(mapper_->GetLatestRender()->request.pose_version, 1u);
  EXPECT_EQ(mapper_->GetLatestRender()->request.frame_count, 2u);
}

TEST_F(OnlineGaussianRenderTest, MandatoryPersistenceAndDecisionPrecedeRender) {
  Append();
  Confirm();
  Append(true);
  Confirm();
  ASSERT_TRUE(Wait([&] {
    const auto render = mapper_->GetLatestRender();
    return render && render->request.query_submap_id == 1;
  }));
  EXPECT_EQ(mapper_->GetLatestRender()->request.blocks.size(), 2u);
  const auto events = peer_->Events();
  const auto checkpoint =
      std::find(events.begin(), events.end(), "checkpoint:0");
  const auto ack = std::find(checkpoint, events.end(), "map_committed:");
  const auto decision = std::find(ack, events.end(), "decision:1");
  const auto render = std::find(decision, events.end(), "joint_render:");
  EXPECT_NE(checkpoint, events.end());
  EXPECT_NE(ack, events.end());
  EXPECT_NE(decision, events.end());
  EXPECT_NE(render, events.end());
}

TEST_F(OnlineGaussianRenderTest, OomDisablesOnlyRenderingAndTrainingContinues) {
  peer_->oom_render = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().failed == 1; }));
  EXPECT_EQ(mapper_->GetStats().failed, 0u);
  EXPECT_FALSE(mapper_->GetLatestRender());
  const auto submitted = mapper_->GetRenderStats().submitted;
  Append();
  Confirm();
  EXPECT_EQ(mapper_->GetRenderStats().submitted, submitted);
}

TEST_F(OnlineGaussianRenderTest, MissingNegotiatedCapabilityFailsGaussian) {
  // A fresh mapper is required to exercise negotiation.
  mapper_->Finish();
  mapper_.reset();
  peer_.reset();
  fs::remove_all(options_.output_directory);
  peer_ = std::make_unique<SubmapPeer>(options_.socket_path);
  peer_->no_render_capability = true;
  mapper_ = std::make_unique<OnlineGaussianMapper>(
      *system_, CameraConfig{"Pinhole", 8, 6, 1, 4, 4, 3.5, 2.5, {}}, options_);
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_FALSE(mapper_->GetLatestRender());
}

TEST_F(OnlineGaussianRenderTest, TimeoutIsFatalRatherThanRecoverableOom) {
  peer_->hold_render = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!mapper_->GetStats().failed &&
         std::chrono::steady_clock::now() < deadline) {
    mapper_->Poll();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(mapper_->GetStats().failed, 1u);
  EXPECT_FALSE(mapper_->GetLatestRender());
  EXPECT_EQ(mapper_->GetRenderStats().in_flight, 0u);
  EXPECT_EQ(mapper_->GetRenderStats().pending, 0u);
  EXPECT_EQ(mapper_->GetRenderStats().pending_storage, 0u);
  EXPECT_EQ(mapper_->GetRenderStats().peak_in_flight, 1u);
}

TEST_F(OnlineGaussianRenderTest, JoinedFinishReleasesPendingStorage) {
  RestartWithShortShutdown();
  hold_joint_publication = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().accepted == 1; }));
  const std::weak_ptr<const GaussianRender> held = mapper_->GetLatestRender();
  EXPECT_EQ(mapper_->GetRenderStats().pending_storage, 1u);
  ASSERT_TRUE(Wait([&] { return joint_publication_waiting.load(); }));
  std::thread release([] {
    std::this_thread::sleep_for(50ms);
    hold_joint_publication = false;
  });
  mapper_->Finish();
  release.join();
  EXPECT_EQ(mapper_->GetRenderStats().in_flight, 0u);
  EXPECT_EQ(mapper_->GetRenderStats().pending_storage, 0u);
  EXPECT_TRUE(held.expired());
  EXPECT_EQ(mapper_->GetRenderStats().accepted, 1u);
}

TEST_F(OnlineGaussianRenderTest, InterruptedFinishClearsTheJoinedRender) {
  RestartWithShortShutdown();
  peer_->hold_render = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
  EXPECT_EQ(mapper_->GetRenderStats().in_flight, 1u);
  mapper_->Finish();
  EXPECT_EQ(mapper_->GetRenderStats().in_flight, 0u);
  EXPECT_EQ(mapper_->GetRenderStats().pending_storage, 0u);
  EXPECT_EQ(mapper_->GetRenderStats().peak_in_flight, 1u);
  peer_->hold_render = false;
}

TEST_F(OnlineGaussianRenderTest,
       UnchangedUnavailableQueryReasonIsDeduplicated) {
  Append(false, false);
  ASSERT_TRUE(Wait([&] {
    const auto stats = mapper_->GetStats();
    // Map synchronization can briefly replace the wait reason during Poll.
    return stats.skipped_no_image == 1 &&
           stats.map_sequence == mapper_->GetMapSnapshot()->map_sequence &&
           mapper_->GetRenderStats().wait_reason == "no_confirmation";
  }));
  const auto waiting = mapper_->GetRenderStats();
  EXPECT_EQ(waiting.wait_map_sequence,
            mapper_->GetMapSnapshot()->map_sequence);
  for (int i = 0; i < 100; ++i) mapper_->Poll();
  EXPECT_EQ(mapper_->GetRenderStats().wait_changes, waiting.wait_changes);
  EXPECT_EQ(mapper_->GetRenderStats().skipped, waiting.skipped);
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().accepted == 1; }));
  EXPECT_GT(mapper_->GetRenderStats().wait_changes, waiting.wait_changes);
}

TEST_F(OnlineGaussianRenderTest, ChangedQueryWaitsForTheRenderInterval) {
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().saved == 1; }));
  Correct();
  ASSERT_TRUE(Wait([&] {
    return mapper_->GetRenderStats().wait_reason == "interval";
  }));
  EXPECT_EQ(mapper_->GetRenderStats().wait_map_sequence,
            mapper_->GetMapSnapshot()->map_sequence);
}

TEST_F(OnlineGaussianRenderTest, UnusableNewestQueryHasItsOwnWaitReason) {
  Append();
  Confirm();
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().saved >= 1; }));
  std::this_thread::sleep_for(110ms);
  peer_->hold_candidate = true;
  Correct(true, 1);
  ASSERT_TRUE(Wait([&] {
    return mapper_->GetRenderStats().wait_reason == "query_unavailable";
  }));
  const auto waiting = mapper_->GetRenderStats();
  for (int i = 0; i < 100; ++i) mapper_->Poll();
  EXPECT_EQ(mapper_->GetRenderStats().wait_changes, waiting.wait_changes);
  peer_->hold_candidate = false;
}

TEST_F(OnlineGaussianRenderTest, PendingMapHasADistinctSynchronizationReason) {
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().saved == 1; }));
  peer_->hold_map_ack = true;
  Append(true);
  ASSERT_TRUE(Wait([&] {
    return peer_->checkpoints == 1 &&
           mapper_->GetRenderStats().wait_reason == "synchronization";
  }));
  const auto waiting = mapper_->GetRenderStats();
  EXPECT_EQ(waiting.wait_map_sequence,
            mapper_->GetMapSnapshot()->map_sequence);
  for (int i = 0; i < 100; ++i) mapper_->Poll();
  EXPECT_EQ(mapper_->GetRenderStats().wait_changes, waiting.wait_changes);
  peer_->hold_map_ack = false;
  Confirm();
}

TEST_F(OnlineGaussianRenderTest, TwoContentAttemptsYieldOnceThenTrainAgain) {
  peer_->hold_commit = true;
  peer_->hold_render = true;
  Append();
  ASSERT_TRUE(Wait([&] { return peer_->decisions == 1; }));
  Append();
  peer_->hold_commit = false;
  Confirm();
  peer_->hold_commit = true;
  ASSERT_TRUE(Wait([&] { return peer_->decisions == 2; }));
  Append();
  peer_->hold_commit = false;
  Confirm();
  ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
  EXPECT_EQ(peer_->views, 2) << testing::PrintToString(peer_->Events());
  peer_->hold_render = false;
  ASSERT_TRUE(Wait([&] { return peer_->views == 3; }));
  Confirm();
  EXPECT_EQ(mapper_->GetStats().failed, 0u);
}

TEST_F(OnlineGaussianRenderTest, MailboxContentionPreservesRenderSyncTurn) {
  CheckRenderTurnWithMailboxContention(false);
}

TEST_F(OnlineGaussianRenderTest, MailboxContentionPreservesRenderDispatchTurn) {
  CheckRenderTurnWithMailboxContention(true);
}

TEST_F(OnlineGaussianRenderTest, ChangingMapAcknowledgementsCannotStarveViews) {
  Append();
  Confirm();
  Append(true);
  Confirm();
  ASSERT_TRUE(Wait([&] {
    const auto render = mapper_->GetLatestRender();
    return render && render->request.query_submap_id == 1;
  }));
  ASSERT_TRUE(Wait([&] {
    return mapper_->GetRenderStats().saved ==
           mapper_->GetRenderStats().accepted;
  }));
  std::this_thread::sleep_for(110ms);
  const auto before = peer_->views.load();
  auto events = peer_->Events();
  auto seen = std::count(events.begin(), events.end(), "map_committed:");
  peer_->hold_map_ack = true;
  Append();
  for (int attempt = 0; attempt < 10 && peer_->views < before + 3; ++attempt) {
    ASSERT_TRUE(Wait([&] {
      events = peer_->Events();
      return std::count(events.begin(), events.end(), "map_committed:") >
                 seen || peer_->views >= before + 3;
    }));
    if (peer_->views >= before + 3) break;
    seen = std::count(events.begin(), events.end(), "map_committed:");
    // Every acknowledgement is already obsolete when the owner receives it.
    Append();
    const auto acknowledged = peer_->acknowledgements.load();
    peer_->hold_map_ack = false;
    ASSERT_TRUE(Wait([&] {
      return peer_->acknowledgements > acknowledged;
    }));
    peer_->hold_map_ack = true;
  }
  EXPECT_GE(peer_->views, before + 3);
  peer_->hold_map_ack = false;
}

TEST_F(OnlineGaussianRenderTest,
       EmptyActivationDoesNotBlockHistoricalRenderAfterPoseOnlyChange) {
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().saved == 1; }));
  Append(true, false);
  ASSERT_TRUE(Wait([&] {
    return mapper_->GetStats().skipped_no_image == 1;
  }));
  Correct();
  ASSERT_TRUE(Wait([&] {
    const auto render = mapper_->GetLatestRender();
    return render && render->request.pose_version == 1;
  }));
  EXPECT_EQ(mapper_->GetLatestRender()->request.query_keyframe_id, 0u);
  EXPECT_EQ(mapper_->GetStats().skipped_no_image, 1u);
}

TEST_F(OnlineGaussianRenderTest, RealWorkerRendersAssetsDuringHistoryRepair) {
  const char* socket = std::getenv("LIVO_REAL_GAUSSIAN_SOCKET");
  const char* output = std::getenv("LIVO_REAL_GAUSSIAN_OUTPUT");
  if (!socket || !output) GTEST_SKIP() << "Real GPU worker was not requested";
  mapper_->Finish();
  mapper_.reset();
  peer_.reset();
  options_.socket_path = socket;
  options_.output_directory = output;
  options_.connect_timeout = 20s;
  options_.shutdown_timeout = 30s;
  options_.joint_render_timeout = 5s;
  mapper_ = std::make_unique<OnlineGaussianMapper>(
      *system_, CameraConfig{"Pinhole", 8, 6, 1, 4, 4, 3.5, 2.5, {}}, options_);
  for (int i = 0; i < 6; ++i) {
    Append(i == 2 || i == 4);
    Confirm();
    ASSERT_TRUE(Wait([&] {
      const auto result = mapper_->GetLatestRender();
      return result && result->request.query_keyframe_id == std::uint64_t(i);
    }));
  }
  Correct(true, 1);
  ASSERT_TRUE(Wait([&] { return mapper_->GetStats().rebuilds >= 1; }));
  ASSERT_TRUE(Wait([&] {
    const auto result = mapper_->GetLatestRender();
    return result && result->request.pose_version == 1 &&
           result->request.query_submap_id == 2;
  }));
  const auto result = mapper_->GetLatestRender();
  ASSERT_EQ(result->request.blocks.size(), 2u);
  EXPECT_EQ(result->request.blocks[0].target.group.primary.id, 1u);
  EXPECT_EQ(result->request.blocks[1].target.group.primary.id, 2u);
  EXPECT_FALSE(result->request.blocks[0].resident);
  EXPECT_FALSE(result->request.blocks[1].resident);
  EXPECT_TRUE(Entry(0).resident);
  mapper_->Finish();
  EXPECT_EQ(mapper_->GetStats().failed, 0u) << mapper_->GetStats().error;
  EXPECT_FALSE(mapper_->GetStats().incomplete_shutdown);
  EXPECT_TRUE(Entry(0).asset_current);
  EXPECT_TRUE(Entry(1).asset_current);
  EXPECT_TRUE(Entry(2).asset_current);
}

TEST_F(OnlineGaussianRenderTest, RealSpatialWorkerSelectsNonadjacentAssets) {
  const char* socket = std::getenv("LIVO_REAL_GAUSSIAN_SOCKET");
  const char* output = std::getenv("LIVO_REAL_GAUSSIAN_OUTPUT");
  if (!socket || !output) GTEST_SKIP() << "Real GPU worker was not requested";
  mapper_->Finish();
  mapper_.reset();
  peer_.reset();
  options_.socket_path = socket;
  options_.output_directory = output;
  options_.joint_render_policy = GaussianRenderPolicy::kSpatial;
  options_.connect_timeout = 20s;
  options_.shutdown_timeout = 30s;
  options_.joint_render_timeout = 5s;
  mapper_ = std::make_unique<OnlineGaussianMapper>(
      *system_, CameraConfig{"Pinhole", 8, 6, 1, 4, 4, 3.5, 2.5, {}}, options_);
  for (int i = 0; i < 8; ++i) {
    Append(i == 2 || i == 4 || i == 6);
    Confirm();
  }
  Correct(true, 5);
  ASSERT_TRUE(Wait([&] {
    return mapper_->GetStats().rebuilds >= 1 && Entry(2).resident;
  }));
  // A rigid loop correction places historical0 beside owner3. The previous
  // group2 remains the resident trainer but lies behind the retained camera.
  auto moved = std::make_shared<PoseSnapshot>(*poses_);
  moved->base_version = moved->version;
  ++moved->version;
  for (std::size_t id : {1, 2})
    for (const auto frame : groups_[id].primary.keyframe_ids)
      moved->poses[frame].map_from_body.translation.z() -= 100;
  poses_ = moved;
  mapper_->ObserveDelta(test::MakePoseDelta(poses_));
  ASSERT_TRUE(Wait([&] {
    const auto result = mapper_->GetLatestRender();
    return result && result->request.pose_version == 2 &&
           result->request.query_submap_id == 3;
  }));
  const auto result = mapper_->GetLatestRender();
  ASSERT_EQ(result->request.blocks.size(), 2u);
  EXPECT_EQ(result->request.policy, GaussianRenderPolicy::kSpatial);
  EXPECT_EQ(result->request.blocks[0].content.submap_id, 0u);
  EXPECT_EQ(result->request.blocks[1].content.submap_id, 3u);
  EXPECT_FALSE(result->request.blocks[0].resident);
  EXPECT_FALSE(result->request.blocks[1].resident);
  EXPECT_TRUE(Entry(2).resident);
  EXPECT_GT(result->changed_pixels, 0);
  EXPECT_EQ(result->capture_time, 107);
  EXPECT_EQ(result->request.candidate_count, 1u);
  mapper_->Finish();
  EXPECT_EQ(mapper_->GetStats().failed, 0u) << mapper_->GetStats().error;
  EXPECT_FALSE(mapper_->GetStats().incomplete_shutdown);
  EXPECT_EQ(mapper_->GetRenderStats().peak_in_flight, 1u);
}

TEST_F(OnlineGaussianRenderTest, SavesAtMostFourOwnedHistoricalPairs) {
  std::ofstream(options_.output_directory / "unrelated.json") << "keep";
  for (int i = 0; i < 6; ++i) {
    Append();
    Confirm();
    ASSERT_TRUE(Wait([&] {
      return mapper_->GetRenderStats().saved == std::uint64_t(i + 1);
    }));
    EXPECT_LE(mapper_->GetRenderStats().peak_pending, 1u);
    EXPECT_LE(mapper_->GetRenderStats().peak_in_flight, 1u);
  }
  int images = 0, metadata = 0;
  for (const auto& path : fs::directory_iterator(options_.output_directory)) {
    const auto name = path.path().filename().string();
    if (name.rfind("joint-render-", 0) != 0) continue;
    images += path.path().extension() == ".png";
    metadata += path.path().extension() == ".json";
    EXPECT_EQ(name.find(".tmp."), std::string::npos);
  }
  EXPECT_EQ(images, 4);
  EXPECT_EQ(metadata, 4);
  EXPECT_TRUE(fs::exists(options_.output_directory / "unrelated.json"));
}

TEST_F(OnlineGaussianRenderTest, WriteFailureDisablesOnlyJointPreview) {
  peer_->hold_render = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return peer_->renders == 1; }));
  const auto name = "joint-render-" + std::to_string(peer_->render_job.load());
  fs::create_directory(options_.output_directory / (name + ".tmp.json"));
  peer_->hold_render = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().failed == 1; }));
  EXPECT_TRUE(mapper_->GetRenderStats().disabled);
  EXPECT_EQ(mapper_->GetRenderSnapshot().status,
            GaussianRenderStatus::kDisabled);
  EXPECT_FALSE(mapper_->GetLatestRender());
  EXPECT_FALSE(fs::exists(options_.output_directory / (name + ".json")));
  EXPECT_EQ(mapper_->GetStats().failed, 0u);
  Append();
  Confirm();
  mapper_->Finish();
  EXPECT_FALSE(mapper_->GetStats().incomplete_shutdown);
}

TEST_F(OnlineGaussianRenderTest, RealWorkerContinuesAfterPreviewRenameFailure) {
  const char* socket = std::getenv("LIVO_REAL_GAUSSIAN_SOCKET");
  const char* output = std::getenv("LIVO_REAL_GAUSSIAN_OUTPUT");
  if (!socket || !output) GTEST_SKIP() << "Real GPU worker was not requested";
  mapper_->Finish();
  mapper_.reset();
  peer_.reset();
  options_.socket_path = socket;
  options_.output_directory = output;
  options_.connect_timeout = 20s;
  options_.shutdown_timeout = 30s;
  options_.joint_render_timeout = 5s;
  mapper_ = std::make_unique<OnlineGaussianMapper>(
      *system_, CameraConfig{"Pinhole", 8, 6, 1, 4, 4, 3.5, 2.5, {}}, options_);
  fail_joint_publication = true;
  Append();
  Confirm();
  ASSERT_TRUE(Wait([&] { return mapper_->GetRenderStats().failed == 1; }));
  EXPECT_TRUE(mapper_->GetRenderStats().disabled);
  EXPECT_EQ(mapper_->GetRenderSnapshot().status,
            GaussianRenderStatus::kDisabled);
  EXPECT_EQ(mapper_->GetStats().failed, 0u);
  EXPECT_FALSE(mapper_->GetLatestRender());
  Append();
  Confirm();
  EXPECT_EQ(mapper_->GetStats().effective_training_jobs, 2u);
  mapper_->Finish();
  EXPECT_FALSE(mapper_->GetStats().incomplete_shutdown);
  EXPECT_TRUE(Entry(0).asset_current);
  for (const auto& path : fs::directory_iterator(options_.output_directory))
    EXPECT_NE(path.path().filename().string().rfind("joint-render-", 0), 0u);
}

class OnlineGaussianFreeCameraTest : public OnlineGaussianRenderTest {
 protected:
  bool UsesFreeCamera() const override { return true; }

  static GaussianFreeCameraRequest CameraRequest(std::uint64_t id) {
    GaussianFreeCameraRequest camera;
    camera.request_id = id;
    camera.width = 8;
    camera.height = 6;
    camera.K << 4., 0., 3.5, 0., 4., 2.5, 0., 0., 1.;
    return camera;
  }

  void HoldFirstCameraMapReply(bool queue_training = true) {
    peer_->hold_commit = true;
    Append();
    ASSERT_TRUE(Wait([&] { return peer_->decisions == 1; }));
    if (queue_training) Append();
    ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(1)));

    const int acknowledged = peer_->acknowledgements;
    peer_->hold_map_reply = true;
    peer_->hold_commit = false;
    ASSERT_TRUE(Wait([&] { return peer_->acknowledgements > acknowledged; }));
    ASSERT_EQ(peer_->views, 1);
    ASSERT_EQ(peer_->free_camera_views, 0);
  }
};

TEST_F(OnlineGaussianFreeCameraTest, OneCameraCanPrecedePendingPreviewSave) {
  ASSERT_NO_FATAL_FAILURE(HoldFirstCameraMapReply(/*queue_training=*/false));
  const auto preview = mapper_->GetLatestPreview();
  ASSERT_TRUE(preview);
  const auto stem = "preview-" + std::to_string(preview->job_id);
  const auto png = options_.output_directory / (stem + ".png");
  const auto json = options_.output_directory / (stem + ".json");
  const auto status = options_.output_directory / "status.json";
  ASSERT_FALSE(fs::exists(png));
  ASSERT_FALSE(fs::exists(json));

  peer_->hold_free_camera = true;
  peer_->hold_map_reply = false;
  ASSERT_TRUE(Wait([&] { return peer_->free_camera_views == 1; }));
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(2)));
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(3)));
  OnlineGaussianMapperTestPeer::ExpireFreeCameraInterval(*mapper_);
  hold_preview_publication = true;
  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] {
    return preview_publication_waiting || peer_->free_camera_views == 2;
  }));
  ASSERT_TRUE(preview_publication_waiting);
  EXPECT_EQ(peer_->free_camera_views, 1);
  ASSERT_TRUE(mapper_->GetLatestFreeCamera());
  EXPECT_EQ(mapper_->GetLatestFreeCamera()->map_sequence,
            mapper_->GetMapSnapshot()->map_sequence);
  EXPECT_FALSE(fs::exists(json));
  if (fs::exists(status)) {
    const cv::FileStorage current(status.string(), cv::FileStorage::READ);
    EXPECT_NE(Text(current["preview"]), png.filename().string());
  }

  hold_preview_publication = false;
  ASSERT_TRUE(Wait([&] {
    if (!fs::exists(status)) return false;
    const cv::FileStorage current(status.string(), cv::FileStorage::READ);
    return static_cast<int>(current["ready"]) == 1 &&
           Text(current["preview"]) == png.filename().string();
  }));
  EXPECT_TRUE(fs::exists(png));
  EXPECT_TRUE(fs::exists(json));
  ASSERT_TRUE(mapper_->GetLatestFreeCamera());
  EXPECT_EQ(mapper_->GetLatestFreeCamera()->camera.request_id, 3u);
}

TEST_F(OnlineGaussianFreeCameraTest,
       PreviewSaveBreaksRepeatedMapSyncWithoutTraining) {
  ASSERT_NO_FATAL_FAILURE(HoldFirstCameraMapReply(/*queue_training=*/false));
  const auto preview = mapper_->GetLatestPreview();
  ASSERT_TRUE(preview);
  const auto file = options_.output_directory /
                    ("preview-" + std::to_string(preview->job_id) + ".json");
  ASSERT_FALSE(fs::exists(file));
  const int first_ack = peer_->acknowledgements;

  // Advance the map sequence without queuing a new training view.
  mapper_->ObserveDelta({{}, {}, poses_->frontier(), {}, {}, {}});
  peer_->hold_map_reply = false;
  ASSERT_TRUE(Wait(
      [&] { return OnlineGaussianMapperTestPeer::HasReply(*mapper_); },
      /*poll=*/false));
  peer_->hold_map_reply = true;
  ASSERT_TRUE(Wait([&] { return peer_->acknowledgements == first_ack + 1; }));
  mapper_->ObserveDelta({{}, {}, poses_->frontier(), {}, {}, {}});
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(2)));
  hold_preview_publication = true;
  peer_->hold_map_reply = false;
  ASSERT_TRUE(Wait([&] {
    return preview_publication_waiting ||
           peer_->acknowledgements > first_ack + 1;
  }));
  ASSERT_TRUE(preview_publication_waiting);
  EXPECT_EQ(peer_->acknowledgements, first_ack + 1);
  EXPECT_EQ(peer_->views, 1);
  EXPECT_EQ(peer_->free_camera_views, 0);

  hold_preview_publication = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetLatestFreeCamera() != nullptr; }));
  EXPECT_TRUE(fs::exists(file));
  EXPECT_EQ(mapper_->GetLatestFreeCamera()->camera.request_id, 2u);
}

TEST_F(OnlineGaussianFreeCameraTest, MapAdvanceReportsExpiryOnce) {
  Append();
  Confirm();
  peer_->hold_free_camera = true;
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(1)));
  ASSERT_TRUE(Wait([&] { return peer_->free_camera_views == 1; }));
  const auto previous = mapper_->GetMapSnapshot();
  Append();
  const auto current = mapper_->GetMapSnapshot();
  ASSERT_GT(current->map_sequence, previous->map_sequence);
  ASSERT_EQ(current->pose_version, previous->pose_version);
  EXPECT_FALSE(mapper_->TakeFreeCameraExpiry());
  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetFreeCameraStats().stale == 1; }));

  EXPECT_FALSE(mapper_->GetLatestFreeCamera());
  const auto expiry = mapper_->TakeFreeCameraExpiry();
  ASSERT_TRUE(expiry);
  EXPECT_EQ(expiry->request_id, 1u);
  EXPECT_EQ(expiry->pose_version, current->pose_version);
  EXPECT_FALSE(mapper_->TakeFreeCameraExpiry());

  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(2)));
  OnlineGaussianMapperTestPeer::ExpireFreeCameraInterval(*mapper_);
  ASSERT_TRUE(Wait([&] { return mapper_->GetLatestFreeCamera() != nullptr; }));
  EXPECT_EQ(mapper_->GetLatestFreeCamera()->camera.request_id, 2u);
  EXPECT_FALSE(mapper_->TakeFreeCameraExpiry());
}

TEST_F(OnlineGaussianFreeCameraTest, SupersededReplyDoesNotReportExpiry) {
  Append();
  Confirm();
  peer_->hold_free_camera = true;
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(1)));
  ASSERT_TRUE(Wait([&] { return peer_->free_camera_views == 1; }));
  Append();
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(2)));
  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetFreeCameraStats().stale == 1; }));
  EXPECT_FALSE(mapper_->TakeFreeCameraExpiry());
}

TEST_F(OnlineGaussianFreeCameraTest, PriorPoseReplyDoesNotReportExpiry) {
  Append();
  Confirm();
  peer_->hold_free_camera = true;
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(1)));
  ASSERT_TRUE(Wait([&] { return peer_->free_camera_views == 1; }));
  Correct();
  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetFreeCameraStats().stale == 1; }));
  EXPECT_FALSE(mapper_->TakeFreeCameraExpiry());
}

TEST_F(OnlineGaussianFreeCameraTest, OneContentTurnYieldsThenTrainingResumes) {
  peer_->hold_commit = true;
  Append();
  ASSERT_TRUE(Wait([&] { return peer_->decisions == 1; }));
  Append();

  GaussianFreeCameraRequest camera;
  camera.request_id = 1;
  camera.width = 8;
  camera.height = 6;
  camera.K << 4., 0., 3.5, 0., 4., 2.5, 0., 0., 1.;
  ASSERT_TRUE(mapper_->RequestFreeCamera(camera));

  const auto acknowledged = peer_->acknowledgements.load();
  peer_->hold_map_reply = true;
  peer_->hold_commit = false;
  ASSERT_TRUE(Wait([&] { return peer_->acknowledgements > acknowledged; }));
  EXPECT_EQ(mapper_->GetFreeCameraStats().submitted, 0u);
  EXPECT_EQ(peer_->views, 1);
  camera.request_id = 2;
  ASSERT_TRUE(mapper_->RequestFreeCamera(camera));
  peer_->hold_free_camera = true;
  peer_->hold_map_reply = false;
  ASSERT_TRUE(Wait([&] {
    return peer_->free_camera_views == 1 || peer_->views == 2;
  }));
  ASSERT_EQ(peer_->free_camera_views, 1)
      << testing::PrintToString(peer_->Events());
  EXPECT_EQ(peer_->views, 1);

  camera.request_id = 3;
  ASSERT_TRUE(mapper_->RequestFreeCamera(camera));
  OnlineGaussianMapperTestPeer::ExpireFreeCameraInterval(*mapper_);
  peer_->hold_candidate = true;
  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] {
    return peer_->views == 2 || peer_->free_camera_views == 2;
  }));
  ASSERT_EQ(peer_->views, 2) << testing::PrintToString(peer_->Events());
  EXPECT_EQ(peer_->free_camera_views, 1);
  const auto first = mapper_->GetLatestFreeCamera();
  ASSERT_TRUE(first);
  EXPECT_EQ(first->camera.request_id, 2u);
  EXPECT_EQ(first->pose_version, 0u);
  EXPECT_EQ(first->map_sequence, mapper_->GetStats().map_sequence);

  peer_->hold_candidate = false;
  ASSERT_TRUE(Wait([&] {
    const auto result = mapper_->GetLatestFreeCamera();
    return result && result->camera.request_id == 3;
  }));
  const auto second = mapper_->GetLatestFreeCamera();
  EXPECT_EQ(second->pose_version, 0u);
  EXPECT_EQ(second->map_sequence, mapper_->GetMapSnapshot()->map_sequence);
  EXPECT_GT(second->map_sequence, first->map_sequence);
}

TEST_F(OnlineGaussianFreeCameraTest, ResyncsObsoleteMapBeforeNextContentTurn) {
  ASSERT_NO_FATAL_FAILURE(HoldFirstCameraMapReply());
  const int first_ack = peer_->acknowledgements;
  const auto bound = mapper_->GetMapSnapshot();
  Append();
  const auto current = mapper_->GetMapSnapshot();
  ASSERT_GT(current->map_sequence, bound->map_sequence);
  ASSERT_EQ(current->pose_version, bound->pose_version);

  peer_->hold_free_camera = true;
  peer_->hold_map_reply = false;
  ASSERT_TRUE(Wait([&] {
    return peer_->free_camera_views == 1 || peer_->views == 2;
  }));
  ASSERT_EQ(peer_->free_camera_views, 1)
      << testing::PrintToString(peer_->Events());
  EXPECT_EQ(peer_->acknowledgements, first_ack + 1);
  EXPECT_EQ(peer_->views, 1);

  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetLatestFreeCamera() != nullptr; }));
  const auto result = mapper_->GetLatestFreeCamera();
  EXPECT_EQ(result->map_sequence, current->map_sequence);
  EXPECT_EQ(result->pose_version, current->pose_version);
  ASSERT_TRUE(Wait([&] { return peer_->views == 2; }));
}

TEST_F(OnlineGaussianFreeCameraTest, CoalescedRequestsCannotExtendResyncBudget) {
  ASSERT_NO_FATAL_FAILURE(HoldFirstCameraMapReply());
  const int first_ack = peer_->acknowledgements;
  Append();
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(2)));
  peer_->hold_map_reply = false;
  // Re-arm the peer before the owner dispatches the second synchronization.
  ASSERT_TRUE(Wait([&] { return OnlineGaussianMapperTestPeer::HasReply(*mapper_); },
                   /*poll=*/false));
  peer_->hold_map_reply = true;
  ASSERT_TRUE(Wait([&] {
    return peer_->acknowledgements > first_ack || peer_->views == 2;
  }));
  ASSERT_EQ(peer_->views, 1) << testing::PrintToString(peer_->Events());
  ASSERT_EQ(peer_->acknowledgements, first_ack + 1);

  Append();
  ASSERT_TRUE(mapper_->RequestFreeCamera(CameraRequest(3)));
  peer_->hold_map_reply = false;
  ASSERT_TRUE(Wait([&] {
    return peer_->views == 2 || peer_->acknowledgements > first_ack + 1;
  }));
  EXPECT_EQ(peer_->views, 2) << testing::PrintToString(peer_->Events());
  EXPECT_EQ(peer_->acknowledgements, first_ack + 1);
  EXPECT_EQ(peer_->free_camera_views, 0);
  EXPECT_EQ(mapper_->GetFreeCameraStats().coalesced, 2u);
}

TEST_F(OnlineGaussianFreeCameraTest, CoalescesAndDropsPriorLoopReply) {
  Append();
  Confirm();
  GaussianFreeCameraRequest camera;
  camera.request_id = 1;
  camera.width = 8;
  camera.height = 6;
  camera.K << 4., 0., 3.5, 0., 4., 2.5, 0., 0., 1.;
  peer_->hold_free_camera = true;
  ASSERT_TRUE(mapper_->RequestFreeCamera(camera));
  ASSERT_TRUE(Wait([&] { return peer_->free_camera_views == 1; }));
  Correct();
  camera.parent_frame = PoseFrame::kMap;
  camera.request_id = 2;
  ASSERT_TRUE(mapper_->RequestFreeCamera(camera));
  camera.request_id = 3;
  ASSERT_TRUE(mapper_->RequestFreeCamera(camera));
  camera.request_id = 2;
  EXPECT_FALSE(mapper_->RequestFreeCamera(camera));
  peer_->hold_free_camera = false;
  ASSERT_TRUE(Wait([&] { return mapper_->GetLatestFreeCamera() != nullptr; }));
  const auto result = mapper_->GetLatestFreeCamera();
  EXPECT_EQ(result->camera.request_id, 3u);
  EXPECT_EQ(result->pose_version, 1u);
  EXPECT_EQ(result->map_sequence, mapper_->GetMapSnapshot()->map_sequence);
  const auto stats = mapper_->GetFreeCameraStats();
  EXPECT_EQ(stats.requested, 3u);
  EXPECT_EQ(stats.coalesced, 1u);
  EXPECT_EQ(stats.submitted, 2u);
  EXPECT_EQ(stats.stale, 1u);
  EXPECT_EQ(stats.accepted, 1u);
}

}  // namespace
}  // namespace livo_atlas
