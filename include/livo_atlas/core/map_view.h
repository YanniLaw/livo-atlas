#ifndef LIVO_ATLAS_CORE_MAP_VIEW_H_
#define LIVO_ATLAS_CORE_MAP_VIEW_H_

#include <cstdint>
#include <filesystem>
#include <memory>
#include <vector>

#include "livo_atlas/frontend/calibration.h"
#include "livo_atlas/io/keyframe_read_view.h"
#include "livo_atlas/mapping/geometry_mapper.h"
#include "livo_atlas/mapping/geometry_submap.h"
#include "livo_atlas/mapping/online_submap.h"
#include "livo_atlas/mapping/pose_snapshot.h"

namespace livo_atlas {

// All fields refer to the same committed prefix. The caller keeps the
// referenced keyframe files available and unchanged while reading.
struct MapView {
  Calibration calibration;
  KeyframeReadView keyframes;
  std::vector<OnlineSubmap> submaps;
  std::shared_ptr<const PoseSnapshot> poses;
};

// Opens the latest view of an online submap dataset after its writer stops.
std::shared_ptr<const MapView> OpenMap(
    const std::filesystem::path& keyframe_directory);

// Each reader belongs to one caller thread and builds geometry on demand.
class MapReader {
 public:
  MapReader(std::shared_ptr<const MapView> view, GeometryOptions options);

  GeometrySubmap ReadSubmap(std::uint64_t id);

 private:
  GeometryMapper mapper_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_CORE_MAP_VIEW_H_
