#ifndef LIVO_ATLAS_CORE_GAUSSIAN_RENDER_OPTIONS_H_
#define LIVO_ATLAS_CORE_GAUSSIAN_RENDER_OPTIONS_H_

#include <chrono>
#include <string>

namespace livo_atlas {

// Publication settings for the jointly rendered Gaussian preview.
struct GaussianRenderOptions {
  bool enabled = false;
  std::string optical_frame = "gaussian_camera_optical";
  std::chrono::milliseconds minimum_interval{1000};
};

// Checks the optical frame and publication interval when rendering is enabled.
void ValidateGaussianRenderOptions(const GaussianRenderOptions& options,
                                   const std::string& map_frame = "map");

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_CORE_GAUSSIAN_RENDER_OPTIONS_H_
