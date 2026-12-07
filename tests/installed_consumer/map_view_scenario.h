#ifndef LIVO_ATLAS_TESTS_INSTALLED_CONSUMER_MAP_VIEW_SCENARIO_H_
#define LIVO_ATLAS_TESTS_INSTALLED_CONSUMER_MAP_VIEW_SCENARIO_H_

#include <Eigen/Core>
#include <charconv>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <string_view>
#include <system_error>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/core/map_view.h"

namespace livo_atlas::test_data {

inline int ReadMapScenario(const std::filesystem::path& keyframes,
                           std::string_view submap_id) {
  std::uint64_t id = 0;
  const char* end = submap_id.data() + submap_id.size();
  const auto [next, parse_error] = std::from_chars(submap_id.data(), end, id);
  if (parse_error != std::errc{} || next != end) {
    LOG(ERROR) << "Invalid submap ID " << submap_id;
    return 2;
  }

  try {
    const auto view = OpenMap(keyframes);
    MapReader reader(view, {});
    const auto submap = reader.ReadSubmap(id);
    const auto& transform = submap.parent_from_submap;
    const Eigen::IOFormat format(Eigen::StreamPrecision, Eigen::DontAlignCols,
                                 ",", ",");
    LOG(INFO) << std::setprecision(std::numeric_limits<double>::max_digits10)
              << "map_read pose_version=" << submap.pose_version
              << " frame_count=" << submap.frame_count
              << " optimized_frame_count=" << submap.optimized_frame_count
              << " submaps=" << view->submaps.size()
              << " submap_id=" << submap.membership.primary.id
              << " anchor=" << submap.membership.primary.anchor_keyframe_id
              << " membership_revision="
              << submap.membership.membership_revision
              << " voxels=" << submap.data->voxels.size()
              << " rotation=" << transform.rotation.format(format)
              << " translation="
              << transform.translation.transpose().format(format);
    return 0;
  } catch (const std::exception& error) {
    LOG(ERROR) << error.what();
    return 1;
  }
}

}  // namespace livo_atlas::test_data

#endif  // LIVO_ATLAS_TESTS_INSTALLED_CONSUMER_MAP_VIEW_SCENARIO_H_
