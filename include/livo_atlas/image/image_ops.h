#ifndef LIVO_ATLAS_IMAGE_IMAGE_OPS_H_
#define LIVO_ATLAS_IMAGE_IMAGE_OPS_H_

#include <cstddef>

#include <opencv2/core.hpp>

namespace livo_atlas {

namespace image_internal {

// The caller supplies the top-left pixel of a valid 2x2 neighborhood.
inline float BilinearGray8(const unsigned char* pixel, std::size_t stride,
                           float sub_x, float sub_y) {
  const float w00 = (1.f - sub_x) * (1.f - sub_y);
  const float w01 = (1.f - sub_x) * sub_y;
  const float w10 = sub_x * (1.f - sub_y);
  const float w11 = 1.f - w00 - w01 - w10;
  return w00 * pixel[0] + w01 * pixel[stride] + w10 * pixel[1] +
         w11 * pixel[stride + 1];
}

}  // namespace image_internal

// Both operations require CV_8UC1. Interpolation additionally requires the full
// 2x2 neighborhood; invalid sampling coordinates throw std::out_of_range.
float InterpolateGray8(const cv::Mat& image, float u, float v);
// Returns zero when the 8x8 score window and its gradient border do not fit.
float ShiTomasiScore(const cv::Mat& image, int u, int v);

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_IMAGE_IMAGE_OPS_H_
