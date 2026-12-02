#ifndef LIVO_ATLAS_TESTS_ROS_COMMON_PROCESSING_TEST_SUPPORT_H_
#define LIVO_ATLAS_TESTS_ROS_COMMON_PROCESSING_TEST_SUPPORT_H_

#include <exception>
#include <functional>
#include <optional>
#include <thread>
#include <utility>

#include "livo_atlas/app/livo_node.h"
#include "livo_atlas/ros_common/processing.h"

namespace livo_atlas::ros_test {

struct LivoNodeAccess {
  static LivoSystem& System(app::LivoNode& node) { return node.system_; }

  static ros_detail::ProcessingEvents& Events(app::LivoNode& node) {
    return node.events_;
  }

  static ros_detail::InputDiagnostics& Diagnostics(app::LivoNode& node) {
    return node.diagnostics_;
  }

  static void PublishResult(app::LivoNode& node, const FrontendResult& result,
                            const ColoredCloud::ConstPtr& cloud,
                            double elapsed,
                            const std::optional<MapCorrection>& correction) {
    node.PublishResult(result, cloud, elapsed, correction);
  }

  static void Fail(app::LivoNode& node, std::exception_ptr error) {
    node.Fail(std::move(error));
  }
};

inline LivoSystem::ResultCallback PublishResults(
    app::LivoNode& node, bool publish_global_pose = false) {
  return [&node, publish_global_pose](const auto& result, const auto& cloud,
                                      double elapsed) {
    std::optional<MapCorrection> correction;
    if (publish_global_pose && result.kind != UpdateKind::kVisual) {
      correction = LivoNodeAccess::System(node).GetMapCorrection();
    }
    LivoNodeAccess::PublishResult(node, result, cloud, elapsed, correction);
  };
}

// Joins on fatal assertion paths before the node or system is destroyed.
class ProcessingThread {
 public:
  ProcessingThread(app::LivoNode& node, bool use_steady_imu_clock,
                   bool publish_global_pose = false,
                   std::function<void()> poll_outputs = {})
      : events_(LivoNodeAccess::Events(node)),
        thread_([&node, use_steady_imu_clock,
                 callbacks = ros_detail::ProcessingCallbacks{
                     PublishResults(node, publish_global_pose),
                     {},
                     std::move(poll_outputs)}] {
          try {
            ros_detail::RunProcessing(LivoNodeAccess::System(node),
                                      LivoNodeAccess::Events(node), callbacks,
                                      use_steady_imu_clock);
          } catch (...) {
            LivoNodeAccess::Fail(node, std::current_exception());
          }
        }) {}

  ~ProcessingThread() { Stop(); }

  void Stop() {
    if (thread_.joinable()) {
      events_.Stop();
      thread_.join();
    }
  }

 private:
  ros_detail::ProcessingEvents& events_;
  std::thread thread_;
};

}  // namespace livo_atlas::ros_test

#endif  // LIVO_ATLAS_TESTS_ROS_COMMON_PROCESSING_TEST_SUPPORT_H_
