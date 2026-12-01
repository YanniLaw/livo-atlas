#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <opencv2/core.hpp>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/gaussian/gaussian_projection.h"
#include "livo_atlas/gaussian/mapper_io.h"
#include "livo_atlas/gaussian/render_metadata_protocol.h"
#include "livo_atlas/mapping/pose_math.h"

namespace {

void Require(bool condition, const char* message) {
  if (!condition) throw std::invalid_argument(message);
}

void Keys(const cv::FileNode& node, const std::set<std::string>& fields) {
  Require(node.isMap() && node.size() == fields.size(),
          "Invalid selector fields");
  for (const auto& field : node)
    Require(fields.count(field.name()), "Unknown selector field");
}

std::uint64_t Id(const cv::FileNode& node) {
  const auto result = livo_atlas::gaussian_mapper_io::ReadId(node);
  Require(static_cast<std::string>(node) == std::to_string(result),
          "Invalid canonical ID");
  return result;
}

double Number(const cv::FileNode& node) {
  Require(node.isInt() || node.isReal(), "Expected a selector number");
  const double value = node;
  Require(std::isfinite(value), "Nonfinite selector number");
  return value;
}

Eigen::Vector3d Bound(const cv::FileNode& node) {
  Require(node.isSeq() && node.size() == 3, "Invalid selector bound");
  return {Number(node[0]), Number(node[1]), Number(node[2])};
}

livo_atlas::RigidTransform Pose(const cv::FileNode& node) {
  Require(node.isSeq() && node.size() == 16, "Invalid selector pose");
  livo_atlas::RigidTransform pose;
  for (int i = 0; i < 16; ++i) {
    const double value = Number(node[i]);
    if (i / 4 == 3)
      Require(std::abs(value - (i == 15 ? 1 : 0)) <= 1e-9,
              "Invalid homogeneous row");
    else if (i % 4 == 3)
      pose.translation[i / 4] = value;
    else
      pose.rotation(i / 4, i % 4) = value;
  }
  livo_atlas::pose_math::Validate(pose);
  return pose;
}

std::string SelectNeighbor(const cv::FileNode& root) {
  Keys(root, {"schema", "camera", "parent_from_body", "owner", "candidates"});
  const auto camera = livo_atlas::DecodeGaussianCamera(root["camera"]);
  const auto candidates = root["candidates"];
  Require(candidates.isSeq() && candidates.size() <= 32, "Too many candidates");
  std::vector<livo_atlas::GaussianSpatialCandidate> sources;
  for (const auto& item : candidates) {
    Keys(item, {"metadata", "parent_from_submap"});
    const auto node = item["metadata"];
    const auto source = node["content"];
    const livo_atlas::GaussianContentId content{
        static_cast<std::string>(source["session_id"]), Id(source["submap_id"]),
        Id(source["source_generation"]), Id(source["content_job_id"])};
    std::vector<std::uint64_t> frames;
    Require(node["extents"].isSeq() && node["extents"].size() <= 10,
            "Invalid extent budget");
    for (const auto& extent : node["extents"])
      frames.push_back(Id(extent["origin_keyframe_id"]));
    const auto metadata =
        livo_atlas::DecodeGaussianRenderMetadata(node, content, frames);
    sources.push_back({content.submap_id, metadata.extents,
                       Pose(item["parent_from_submap"])});
  }
  const auto result = livo_atlas::SelectGaussianSpatialNeighbor(
      sources, camera, Pose(root["parent_from_body"]), Id(root["owner"]));
  return livo_atlas::gaussian_mapper_io::Json([&](auto& out) {
    out << "schema" << 1 << "selected_id"
        << (result.submap_id ? std::to_string(*result.submap_id) : "")
        << "candidate_count" << static_cast<int>(result.candidate_count)
        << "candidate_pixels"
        << static_cast<int>(result.projection.candidate_pixels)
        << "projection_uncertain"
        << static_cast<int>(result.projection.uncertain);
  });
}

livo_atlas::GaussianCamera FreeCamera(const cv::FileNode& node) {
  Keys(node, {"width", "height", "K"});
  Require(node["width"].isInt() && node["height"].isInt(),
          "Invalid selector image dimensions");
  const auto intrinsic = node["K"];
  Require(intrinsic.isSeq() && intrinsic.size() == 9,
          "Invalid selector camera K shape");
  livo_atlas::GaussianCamera camera;
  camera.width = node["width"];
  camera.height = node["height"];
  for (int i = 0; i < 9; ++i) camera.K(i / 3, i % 3) = Number(intrinsic[i]);
  return camera;
}

std::string RankView(const cv::FileNode& root) {
  Keys(root, {"schema", "camera", "camera_from_parent", "candidates"});
  const auto camera = FreeCamera(root["camera"]);
  const auto candidates = root["candidates"];
  Require(candidates.isSeq() && candidates.size() <= 32, "Too many candidates");
  std::vector<livo_atlas::GaussianSpatialCandidate> sources;
  sources.reserve(candidates.size());
  for (const auto& item : candidates) {
    Keys(item, {"submap_id", "parent_from_submap", "extents"});
    const auto extents = item["extents"];
    Require(extents.isSeq() && extents.size() > 0 && extents.size() <= 10,
            "Invalid extent budget");
    livo_atlas::GaussianSpatialCandidate source;
    source.submap_id = Id(item["submap_id"]);
    source.parent_from_submap = Pose(item["parent_from_submap"]);
    source.extents.reserve(extents.size());
    for (const auto& extent : extents) {
      Keys(extent, {"origin_keyframe_id", "min", "max", "max_scale"});
      source.extents.push_back({Id(extent["origin_keyframe_id"]),
                                Bound(extent["min"]), Bound(extent["max"]),
                                Number(extent["max_scale"])});
    }
    sources.push_back(std::move(source));
  }
  const auto ranked = livo_atlas::RankVisibleGaussianSubmaps(
      sources, camera, Pose(root["camera_from_parent"]));
  return livo_atlas::gaussian_mapper_io::Json([&](auto& out) {
    out << "schema" << 2 << "ranked" << "[";
    for (const auto& item : ranked) {
      out << "{";
      livo_atlas::gaussian_mapper_io::Id(out, "submap_id", item.submap_id);
      out << "candidate_pixels"
          << static_cast<int>(item.projection.candidate_pixels)
          << "distance" << item.projection.distance << "projection_uncertain"
          << static_cast<int>(item.projection.uncertain) << "}";
    }
    out << "]";
  });
}

}  // namespace

int main(int argc, char** argv) {
  livo_atlas::InitializeLogging(argv[0]);
  if (argc != 3) {
    LOG(ERROR)
        << "Usage: livo_atlas_select_gaussian_neighbor INPUT_JSON OUTPUT_JSON";
    return 2;
  }
  try {
    const std::filesystem::path input(argv[1]), output(argv[2]);
    Require(std::filesystem::is_regular_file(input) &&
                std::filesystem::file_size(input) <= 512 * 1024 &&
                !std::filesystem::exists(output),
            "Invalid selector input/output");
    std::ifstream stream(input, std::ios::binary);
    std::string raw(512 * 1024 + 1, '\0');
    stream.read(raw.data(), raw.size());
    raw.resize(stream.gcount());
    Require(!stream.bad() && !raw.empty() && raw.size() <= 512 * 1024,
            "Selector input exceeds budget");
    cv::FileStorage document(raw,
                             cv::FileStorage::READ | cv::FileStorage::MEMORY);
    const auto root = document.root();
    Require(root["schema"].isInt(), "Invalid selector schema");
    const int schema = root["schema"];
    Require(schema == 1 || schema == 2, "Invalid selector schema");
    livo_atlas::gaussian_mapper_io::WriteFile(
        output, schema == 1 ? SelectNeighbor(root) : RankView(root));
    return 0;
  } catch (const std::exception& error) {
    LOG(ERROR) << error.what();
    return 1;
  }
}
