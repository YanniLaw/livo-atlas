#include <chrono>
#include <exception>
#include <filesystem>
#include <string>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/io/keyframe_store.h"
#include "livo_atlas/loop_closure/loop_closure.h"
#include "livo_atlas/pose_graph/loop_worker.h"

namespace livo_atlas {
namespace {

bool RunLoopQuery(const std::filesystem::path& directory) {
  Calibration calibration;
  calibration.camera = {"Pinhole", 32, 24, 1, 10, 10, 16, 12, {}};
  KeyframeStore frames(directory, calibration);
  PointCloud::Ptr cloud(new PointCloud);
  cloud->push_back(Point{});
  Keyframe frame;
  frame.cloud = cloud;
  frames.Append(frame);

  LoopAdmissionInput input;
  input.raw_poses = {frame.odom_from_body};
  input.poses = MaterializePoseSnapshot({}, input.raw_poses, 1);
  LoopSubmapInfo submap;
  submap.membership = {{0, 0, {0}}, {}, 2, OnlineSubmapState::kSealed};
  submap.frame_count = 1;
  input.submaps.push_back(submap);

  const LoopTask task{1, input, {0.}, frames.CaptureReadView()};
  if (LoopClosure({}).Run(task).status != LoopAdmissionStatus::kNoCandidate)
    return false;
  LoopWorker worker([](const LoopTask& task) { return RunLoopTask(task, {}); });
  worker.Submit(task);
  worker.Wait();
  const auto result = worker.Take();
  return result && !result->error && result->task.task_id == task.task_id &&
         result->admission &&
         result->admission->status == LoopAdmissionStatus::kNoCandidate;
}

}  // namespace
}  // namespace livo_atlas

int main(int, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const auto directory = std::filesystem::temp_directory_path() /
                         ("livo-sdk-pose-graph-" + std::to_string(now.count()));
  bool passed = false;
  try {
    passed = livo_atlas::RunLoopQuery(directory);
  } catch (const std::exception& error) {
    LOG(ERROR) << error.what();
  }
  std::filesystem::remove_all(directory);
  return passed ? 0 : 1;
}
