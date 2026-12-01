#include "livo_atlas/gaussian/free_camera_protocol.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "livo_atlas/gaussian/mapper_io.h"
#include "livo_atlas/gaussian/render_validation.h"
#include "livo_atlas/gaussian/submap_protocol.h"

namespace livo_atlas {
namespace {

const char* FrameName(PoseFrame frame) {
  return frame == PoseFrame::kMap ? "map" : "odom";
}

}  // namespace

bool IsValidGaussianFreeCameraRequest(
    const GaussianFreeCameraRequest& camera) noexcept {
  if (!camera.request_id ||
      (camera.parent_frame != PoseFrame::kOdom &&
       camera.parent_frame != PoseFrame::kMap) ||
      !camera.K.cast<float>().allFinite() ||
      static_cast<float>(camera.K(0, 0)) <= 0 ||
      static_cast<float>(camera.K(1, 1)) <= 0)
    return false;
  try {
    GaussianCamera geometry;
    geometry.width = camera.width;
    geometry.height = camera.height;
    geometry.K = camera.K;
    ValidateRenderCamera(geometry);
    ValidateRenderPose(camera.camera_from_parent);
    return true;
  } catch (...) {
    return false;
  }
}

GaussianMessage EncodeFreeCameraRequest(
    const std::string& session_id, std::uint64_t job_id,
    const GaussianFreeCameraRequest& camera, std::uint64_t map_sequence,
    std::uint64_t pose_version,
    const std::vector<GaussianFreeCameraSource>& sources) {
  using gaussian_mapper_io::Base;
  using gaussian_mapper_io::Id;
  using gaussian_mapper_io::Transform;
  if (!IsValidGaussianFreeCameraRequest(camera))
    throw std::invalid_argument("Invalid Gaussian free camera");
  return {gaussian_mapper_io::Json([&](auto& out) {
            Base(out, "free_camera", session_id, 2);
            Id(out, "job_id", job_id);
            Id(out, "request_id", camera.request_id);
            Id(out, "map_sequence", map_sequence);
            Id(out, "pose_version", pose_version);
            out << "parent_frame" << FrameName(camera.parent_frame) << "width"
                << camera.width << "height" << camera.height << "K" << "[";
            for (int i = 0; i < 9; ++i) out << camera.K(i / 3, i % 3);
            out << "]";
            Transform(out, "camera_from_parent", camera.camera_from_parent);
            out << "sources" << "[";
            for (const auto& source : sources) {
              if (source.content.session_id != session_id)
                throw std::invalid_argument("Free camera source session differs");
              out << "{";
              Id(out, "submap_id", source.content.submap_id);
              Id(out, "source_generation", source.content.source_generation);
              Id(out, "content_job_id", source.content.content_job_id);
              Id(out, "asset_id", source.asset_id);
              out << "gaussian_count" << source.gaussian_count;
              Transform(out, "parent_from_submap", source.parent_from_submap);
              out << "}";
            }
            out << "]";
          }),
          {}};
}

GaussianFreeCameraResult DecodeFreeCameraReply(
    GaussianMessage response, const std::string& session_id,
    std::uint64_t job_id, const GaussianFreeCameraRequest& camera,
    std::uint64_t map_sequence, std::uint64_t pose_version,
    const std::vector<GaussianFreeCameraSource>& sources, std::string* error) {
  using gaussian_mapper_io::ReadId;
  const cv::FileStorage header(
      response.header_json, cv::FileStorage::READ | cv::FileStorage::MEMORY |
                                cv::FileStorage::FORMAT_JSON);
  const auto kind = static_cast<std::string>(header["type"]);
  const bool failed = kind == "free_camera_error";
  const auto json = gaussian_mapper_io::Parse(
      response, failed ? "free_camera_error" : "free_camera_ok", session_id, 2);
  ValidateGaussianSubmapMessage(json.root(), response.body);
  if (ReadId(json["job_id"]) != job_id ||
      ReadId(json["request_id"]) != camera.request_id ||
      ReadId(json["map_sequence"]) != map_sequence ||
      ReadId(json["pose_version"]) != pose_version ||
      static_cast<std::string>(json["parent_frame"]) !=
          FrameName(camera.parent_frame) ||
      static_cast<int>(json["width"]) != camera.width ||
      static_cast<int>(json["height"]) != camera.height)
    throw std::invalid_argument("Free camera reply identity differs");

  GaussianFreeCameraResult result;
  result.camera = camera;
  result.map_sequence = map_sequence;
  result.pose_version = pose_version;
  if (failed) {
    *error = static_cast<std::string>(json["message"]);
    return result;
  }
  error->clear();
  int count = 0;
  for (const auto& value : json["selected_ids"]) {
    const auto id = ReadId(value);
    auto source = std::find_if(sources.begin(), sources.end(),
                               [id](const auto& item) {
                                 return item.content.submap_id == id;
                               });
    if (source == sources.end())
      throw std::invalid_argument("Free camera selected an unknown source");
    count += source->gaussian_count;
    result.selected_ids.push_back(id);
  }
  result.gaussian_count = json["gaussian_count"];
  if (result.gaussian_count != count)
    throw std::invalid_argument("Free camera selected count differs");
  result.covered_pixels = json["covered_pixels"];
  result.selection_seconds = json["selection_seconds"];
  result.render_seconds = json["render_seconds"];
  result.gpu_peak_allocated_bytes = ReadId(json["gpu_peak_allocated_bytes"]);
  result.rgb = std::move(response.body);
  return result;
}

bool IsCurrentFreeCameraReply(const GaussianFreeCameraResult& result,
                              std::uint64_t map_sequence,
                              const PoseFrontier& frontier,
                              std::uint64_t last_accepted_id) noexcept {
  return result.camera.request_id > last_accepted_id &&
         result.map_sequence == map_sequence &&
         result.pose_version == frontier.version &&
         result.camera.parent_frame == frontier.parent_frame;
}

}  // namespace livo_atlas
