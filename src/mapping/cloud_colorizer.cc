#include "livo_atlas/mapping/cloud_colorizer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <stdexcept>

#include "livo_atlas/camera/camera_factory.h"

namespace livo_atlas {
namespace {

Eigen::Vector3f SampleColor(const cv::Mat& image,
                            const Eigen::Vector2d& pixel) {
  const float u = pixel.x();
  const float v = pixel.y();
  const int x = std::floor(u);
  const int y = std::floor(v);
  const float sub_u = u - x;
  const float sub_v = v - y;
  const float top_left = (1.0 - sub_u) * (1.0 - sub_v);
  const float top_right = sub_u * (1.0 - sub_v);
  const float bottom_left = (1.0 - sub_u) * sub_v;
  const float bottom_right = sub_u * sub_v;
  const auto* top = image.ptr<unsigned char>(y) + x * 3;
  const auto* bottom = image.ptr<unsigned char>(y + 1) + x * 3;
  Eigen::Vector3f color;
  for (int channel = 0; channel < 3; ++channel) {
    color[channel] = top_left * top[channel] + top_right * top[channel + 3] +
                     bottom_left * bottom[channel] +
                     bottom_right * bottom[channel + 3];
  }
  return color;
}

}  // namespace

void ValidateCloudColorizerOptions(const CloudColorizerOptions& options) {
  if (options.scan_interval <= 0) {
    throw std::invalid_argument("publish/pub_scan_num must be positive");
  }
  if (options.max_pending_points <= 0) {
    throw std::invalid_argument("publish/max_pending_color_points must be positive");
  }
}

CloudColorizer::CloudColorizer(const CloudColorizerOptions& options)
    : options_(options) {
  ValidateCloudColorizerOptions(options_);
  if (options_.mode == FrontendMode::kLidarInertialVisual) {
    camera_ = CreateCamera(options_.camera);
    if (!camera_) throw std::invalid_argument("Invalid output camera");
  }
}

ColoredCloud::ConstPtr CloudColorizer::Process(const FrontendResult& result) {
  if (!result.updated || !result.world_cloud || result.world_cloud->empty()) {
    return {};
  }
  ColoredCloud::Ptr colored(new ColoredCloud);
  ++scan_count_;
  if (result.kind == UpdateKind::kVisual) {
    if (result.color_image.type() != CV_8UC3 || result.color_image.empty() ||
        result.color_image.cols != camera_->width() ||
        result.color_image.rows != camera_->height()) {
      throw std::invalid_argument("Output image must match the BGR camera");
    }
    AppendPending(*result.world_cloud);
    if (scan_count_ >= options_.scan_interval) {
      scan_count_ = 1;
      Colorize(result, colored.get());
    }
  }
  if (!colored->empty()) {
    PointCloud::VectorType().swap(pending_);
    oldest_pending_point_ = 0;
  }
  return colored;
}

CloudColorizerStats CloudColorizer::GetStats() const {
  return {pending_.size(), peak_pending_points_, dropped_points_};
}

void CloudColorizer::AppendPending(const PointCloud& cloud) {
  const auto limit = static_cast<std::size_t>(options_.max_pending_points);
  const auto incoming_count = std::min(cloud.size(), limit);
  const auto append_count = std::min(incoming_count, limit - pending_.size());
  const auto new_size = pending_.size() + append_count;
  if (new_size > pending_.capacity()) {
    pending_.reserve(std::min(limit, std::max(new_size, 2 * pending_.capacity())));
  }
  const auto first = cloud.points.end() - incoming_count;
  pending_.insert(pending_.end(), first, first + append_count);

  // Reuse the oldest slots once the buffer reaches its limit.
  const auto overwrite_count = incoming_count - append_count;
  if (overwrite_count != 0) {
    const auto tail_count =
        std::min(overwrite_count, limit - oldest_pending_point_);
    const auto remaining = first + append_count;
    std::copy_n(remaining, tail_count, pending_.begin() + oldest_pending_point_);
    std::copy_n(remaining + tail_count, overwrite_count - tail_count,
                pending_.begin());
    oldest_pending_point_ = (oldest_pending_point_ + overwrite_count) % limit;
  }
  dropped_points_ += (cloud.size() - incoming_count) + overwrite_count;
  peak_pending_points_ = std::max(peak_pending_points_, pending_.size());
}

void CloudColorizer::Colorize(const FrontendResult& result,
                              ColoredCloud* colored) {
  colored->reserve(pending_.size());
  std::size_t pending_index = oldest_pending_point_;
  for (std::size_t i = 0; i < pending_.size(); ++i) {
    const auto& point = pending_[pending_index];
    if (++pending_index == pending_.size()) pending_index = 0;
    const Eigen::Vector3d world(point.x, point.y, point.z);
    const Eigen::Vector3d local = result.camera_from_world_rotation * world +
                                  result.camera_from_world_translation;
    if (!local.allFinite() || local.z() <= 0) continue;
    const Eigen::Vector2d pixel = camera_->Project(local);
    if (!pixel.allFinite() ||
        pixel.cwiseAbs().maxCoeff() > std::numeric_limits<int>::max()) {
      continue;
    }
    if (!camera_->IsInFrame(pixel.cast<int>(), 3)) continue;
    const Eigen::Vector3f color = SampleColor(result.color_image, pixel);
    pcl::PointXYZRGB output;
    output.x = point.x;
    output.y = point.y;
    output.z = point.z;
    output.r = color[2];
    output.g = color[1];
    output.b = color[0];
    if (local.norm() > options_.minimum_color_distance) {
      colored->push_back(output);
    }
  }
}

CloudColorizer::~CloudColorizer() = default;

}  // namespace livo_atlas
