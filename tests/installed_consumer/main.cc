#include <exception>
#include <string>
#include <string_view>

#include "export_scenario.h"
#include "geometry_scenario.h"
#include "map_view_scenario.h"
#include "online_submap_scenario.h"
#include "scenario.h"
#include "system_scenario.h"

#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/timing.h"

#ifdef LIVO_TEST_ROS2_SUBMAP_HEADER
#include "livo_atlas/ros2/submap_publisher.h"
#endif

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  if (argc > 1 && std::string_view(argv[1]) == "--read-map") {
    if (argc != 4) return 2;
    return livo_atlas::test_data::ReadMapScenario(argv[2], argv[3]);
  }
  if (argc != 1) {
    if (argc != 3 || (std::string(argv[1]) != "--online-fixtures" &&
                      std::string(argv[1]) != "--geometry-fixtures"))
      return 2;
    try {
      livo_atlas::test_data::WriteOnlineFixtures(argv[2]);
    } catch (const std::exception& error) {
      LOG(ERROR) << error.what();
      return 1;
    }
    return 0;
  }
  for (auto mode : {livo_atlas::FrontendMode::kLidarOnly,
                    livo_atlas::FrontendMode::kLidarInertial,
                    livo_atlas::FrontendMode::kLidarInertialVisual}) {
    if (!livo_atlas::test_data::RunFrontendScenario(mode)) return 1;
    if (!livo_atlas::test_data::RunSystemScenario(mode)) return 1;
    if (!livo_atlas::test_data::RunSystemScenario(mode, true)) return 1;
  }
  if (!livo_atlas::test_data::RunColmapScenario()) return 1;
  try {
    livo_atlas::test_data::RunGeometryScenario();
  } catch (const std::exception& error) {
    LOG(ERROR) << error.what();
    return 1;
  }
  livo_atlas::InitializeStageTimings();
  livo_atlas::LogStageSeconds("installed_consumer", 0.0);
  livo_atlas::FlushStageTimings();
  LOG(INFO)
      << "Installed core: repeated LO, LIO, tracked VIO and online submaps "
         "and geometry submaps passed";
}
