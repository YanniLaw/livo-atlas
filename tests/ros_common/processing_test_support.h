#ifndef LIVO_ATLAS_TESTS_ROS_COMMON_PROCESSING_TEST_SUPPORT_H_
#define LIVO_ATLAS_TESTS_ROS_COMMON_PROCESSING_TEST_SUPPORT_H_

#include <exception>
#include <functional>
#include <optional>
#include <thread>
#include <utility>

#include "ros_common/processing.h"

namespace livo_atlas::ros_test {

template <typename Node>
LivoSystem::ResultCallback PublishResults(Node& node, LivoSystem& system,
                                          bool global_output = false) {
  return [&node, &system, global_output](const auto& result, const auto& cloud,
                                       double elapsed) {
    std::optional<MapCorrection> correction;
    if (global_output && result.kind != UpdateKind::kVisual) {
      correction = system.GetMapCorrection();
    }
    node.PublishResult(result, cloud, elapsed, correction);
  };
}

// Joins on fatal assertion paths before the node or system is destroyed.
class ProcessingThread {
 public:
  template <typename Node>
  ProcessingThread(ros_detail::SensorDispatcher& dispatcher, LivoSystem& system,
                   ros_detail::ProcessingEvents& events, Node& node,
                   bool use_steady_imu_clock, bool global_output = false,
                   std::function<void()> poll_outputs = {})
      : events_(events),
        thread_([&dispatcher, &system, &events, &node, use_steady_imu_clock,
                 callbacks = ros_detail::ProcessingCallbacks{
                     PublishResults(node, system, global_output), {},
                     std::move(poll_outputs)}] {
          try {
            ros_detail::RunProcessing(dispatcher, system, events, callbacks,
                                      use_steady_imu_clock);
          } catch (...) {
            node.Fail(std::current_exception());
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
