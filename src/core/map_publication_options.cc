#include "livo_atlas/core/map_publication_options.h"

#include <algorithm>
#include <stdexcept>

namespace livo_atlas {

void ValidateMapPublicationOptions(const MapPublicationOptions& options) {
  if (options.trajectory.enabled && !options.enabled)
    throw std::invalid_argument(
        "Trajectory output requires global_output.enabled");
  if (options.geometry.enabled && !options.enabled)
    throw std::invalid_argument(
        "Geometry map output requires global_output.enabled");
  ValidateTrajectoryOutputOptions(options.trajectory);
  ValidateGeometryMapOutputOptions(options.geometry);
  if (!options.enabled) return;
  const auto& frame = options.map_frame;
  if (options.geometry.enabled && frame.size() > 256)
    throw std::invalid_argument("Geometry map frame exceeds 256 bytes");
  if (frame.empty() || frame.front() == '/' || frame.back() == '/' ||
      frame.find("//") != std::string::npos || frame == "camera_init" ||
      frame == "aft_mapped" || frame == "world" ||
      !std::all_of(frame.begin(), frame.end(), [](unsigned char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
               (c >= '0' && c <= '9') || c == '_' || c == '/';
      }))
    throw std::invalid_argument(
        "global_output.map_frame must be a distinct ASCII frame name with "
        "nonempty slash-separated segments");
}

}  // namespace livo_atlas
