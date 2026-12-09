#include "livo_atlas/frontend/vision/image_options.h"

#include <cstdint>
#include <limits>
#include <stdexcept>

namespace livo_atlas {

ImageGrid ComputeImageGrid(int width, int height, int cell_size, int rows) {
  if (width <= 0 || height <= 0 || cell_size <= 0) {
    throw std::invalid_argument(
        "VIO image and grid dimensions must be positive");
  }
  if (cell_size <= 10) {
    if (rows <= 0) {
      throw std::invalid_argument("vio.grid_n_height must be positive");
    }
    cell_size = height / rows;
  }
  if (cell_size == 0 || cell_size > width || cell_size > height) {
    throw std::invalid_argument(
        "VIO grid is incompatible with camera dimensions");
  }
  const int columns = width / cell_size + (width % cell_size != 0);
  rows = height / cell_size + (height % cell_size != 0);
  if (std::int64_t{columns} * rows > std::numeric_limits<int>::max()) {
    throw std::invalid_argument("VIO grid exceeds its index range");
  }
  return {cell_size, columns, rows};
}

std::string ValidateImageOptions(const CameraConfig& camera,
                                 const VisualOptions& visual_options) {
  const std::string error = ValidateCameraConfig(camera);
  if (!error.empty()) return error;
  const int width = static_cast<int>(camera.width * camera.scale);
  const int height = static_cast<int>(camera.height * camera.scale);
  try {
    ComputeImageGrid(width, height, visual_options.grid_size,
                     visual_options.grid_rows);
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  if (visual_options.patch_size <= 0 || visual_options.patch_size % 2 != 0) {
    return "vio/patch_size must be a positive even number";
  }
  // Search can add two to the largest pyramid index (levels - 1).
  if (visual_options.patch_pyramid_levels <= 0 ||
      visual_options.patch_pyramid_levels > 28) {
    return "vio/patch_pyrimid_level is outside the index range";
  }
  constexpr int kMaxIndex = std::numeric_limits<int>::max();
  const std::int64_t patch_area =
      std::int64_t{visual_options.patch_size} * visual_options.patch_size;
  if (patch_area > kMaxIndex / visual_options.patch_pyramid_levels) {
    return "vio/patch_size exceeds the patch index range";
  }
  const std::int64_t scale = std::int64_t{1}
                             << (visual_options.patch_pyramid_levels + 1);
  if ((visual_options.patch_size / 2 + 1) > kMaxIndex / scale ||
      width > kMaxIndex / scale) {
    return "vio/patch_pyrimid_level exceeds image index bounds";
  }
  return {};
}
}  // namespace livo_atlas
