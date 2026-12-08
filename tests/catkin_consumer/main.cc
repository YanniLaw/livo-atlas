#include <string_view>

#include "livo_atlas/camera/camera_config.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/ros1/submap_publisher.h"
#include "map_view_scenario.h"
#include "scenario.h"

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  if (argc > 1 && std::string_view(argv[1]) == "--read-map") {
    if (argc != 4) return 2;
    return livo_atlas::test_data::ReadMapScenario(argv[2], argv[3]);
  }
  livo_atlas::CameraConfig camera{
      "Pinhole", 32, 24, 1, 10, 10, 16, 12, {}};
  if (!livo_atlas::ValidateCameraConfig(camera).empty()) return 1;
  camera.width = 0;
  if (livo_atlas::ValidateCameraConfig(camera).empty()) return 2;
  for (auto mode : {livo_atlas::FrontendMode::kLidarOnly,
                    livo_atlas::FrontendMode::kLidarInertial,
                    livo_atlas::FrontendMode::kLidarInertialVisual}) {
    if (!livo_atlas::test_data::RunFrontendScenario(mode)) return 3;
  }
  livo_atlas::InitializeStageTimings();
  livo_atlas::LogStageSeconds("catkin_consumer", 0.0);
  livo_atlas::FlushStageTimings();
  LOG(INFO) << "Separate catkin consumer passed LO/LIO/VIO and validation";
}
