#include <string>

#include "installed_consumer/scenario.h"
#include "livo_atlas/frontend/frontend.h"

#include "livo_atlas/common/logging.h"

namespace {

bool CreateAndDestroyPopulatedFrontend(bool create_map) {
  livo_atlas::FrontendOptions options;
  auto& camera = options.calibration.camera;
  camera.model = "Pinhole";
  camera.width = 512;
  camera.height = 512;
  camera.fx = camera.fy = 200;
  camera.cx = camera.cy = 256;
  livo_atlas::Frontend frontend(options);
  if (!create_map) return true;
  livo_atlas::SynchronizedUpdate input;
  input.kind = livo_atlas::UpdateKind::kLidarOnly;
  input.scan_start_time = 100;
  input.timestamp = 100.125;
  livo_atlas::PointCloud::Ptr cloud(new livo_atlas::PointCloud);
  for (int i = 0; i < 2; ++i) {
    livo_atlas::Point point{};
    point.x = 2 + i;
    point.curvature = 125 * i;
    cloud->push_back(point);
  }
  input.cloud = cloud;
  const auto result = frontend.Process(input);
  return result.updated && result.world_cloud && !result.world_cloud->empty();
}

}  // namespace

// LeakSanitizer supplies the post-destruction assertion and nonzero exit
// status. It also observes allocations made by the unchanged estimator shared
// library.
int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  const std::string mode = argc == 2 ? argv[1] : "";
  if (argc > 2 || (!mode.empty() && mode != "--no-map" && mode != "--visual"))
    return 2;
  for (int i = 0; i < 4; ++i) {
    const bool passed =
        mode == "--visual"
            ? livo_atlas::test_data::RunFrontendScenario(
                  livo_atlas::FrontendMode::kLidarInertialVisual, 6)
            : CreateAndDestroyPopulatedFrontend(mode.empty());
    if (!passed) {
      LOG(ERROR) << "Lifecycle check did not create a populated map";
      return 1;
    }
  }
  return 0;
}
