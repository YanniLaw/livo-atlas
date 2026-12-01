#include <gtest/gtest.h>

#include <stdexcept>

#include "gaussian/render_test_helpers.h"
#include "livo_atlas/core/online_gaussian_options.h"
#include "livo_atlas/gaussian/free_camera_protocol.h"

namespace livo_atlas {
namespace {

// Alter parsed values, preserving valid JSON and every unrelated identity.
void CopyChangedNumber(cv::FileStorage& out, const cv::FileNode& node,
                       const std::string& key, double value) {
  if (node.isMap()) {
    out << "{";
    for (const auto& child : node) {
      out << child.name();
      if (child.name() == key) out << value;
      else CopyChangedNumber(out, child, key, value);
    }
    out << "}";
  } else if (node.isSeq()) {
    out << "[";
    for (const auto& child : node)
      CopyChangedNumber(out, child, key, value);
    out << "]";
  } else {
    test::CopyJson(out, node);
  }
}

GaussianMessage ChangedNumber(GaussianMessage message,
                              const std::string& key, double value) {
  cv::FileStorage input(message.header_json,
                        cv::FileStorage::READ | cv::FileStorage::MEMORY);
  message.header_json = gaussian_mapper_io::Json([&](auto& out) {
    for (const auto& child : input.root()) {
      out << child.name();
      if (child.name() == key) out << value;
      else CopyChangedNumber(out, child, key, value);
    }
  });
  return message;
}

TEST(GaussianRenderPolicyTest, SpatialPolicyRequiresEveryRenderPrerequisite) {
  OnlineGaussianOptions options;
  options.joint_render_policy = GaussianRenderPolicy::kSpatial;
  EXPECT_THROW(ValidateOnlineGaussianOptions(options), std::invalid_argument);
  options.enabled = true;
  options.socket_path = "/tmp/spatial-options.sock";
  options.output_directory = "/tmp/spatial-options";
  EXPECT_THROW(ValidateOnlineGaussianOptions(options), std::invalid_argument);
  options.persist_submaps = true;
  EXPECT_THROW(ValidateOnlineGaussianOptions(options), std::invalid_argument);
  options.joint_render_enabled = true;
  EXPECT_NO_THROW(ValidateOnlineGaussianOptions(options));
  options = {};
  options.joint_render_policy = static_cast<GaussianRenderPolicy>(2);
  EXPECT_THROW(ValidateOnlineGaussianOptions(options), std::invalid_argument);
}

TEST(RenderProtocol, EarlierRetainedOwnerCameraIsRejected) {
  auto request = test::RenderRequest();
  request.query_keyframe_id = 4;
  request.parent_from_body.translation.x() = 4;
  EXPECT_THROW(EncodeGaussianRenderRequest(request), std::invalid_argument);
}

TEST(RenderProtocol, OwnedRequestPreservesLargeIdsAndAllCanonicalBodies) {
  const auto expected = test::RenderRequest();
  const auto message = EncodeGaussianRenderRequest(expected);
  const auto decoded = DecodeGaussianRenderRequest(message);
  EXPECT_EQ(decoded.job_id, 9007199254740993ULL);
  EXPECT_EQ(message.body.size(), 640u);
  EXPECT_EQ(decoded.blocks.size(), 2u);
  EXPECT_EQ(decoded.blocks[1].target.submap_from_body[1].translation.x(), 1);
  EXPECT_EQ(decoded.parent_from_body.translation.x(), 5);
}

TEST(RenderProtocol, ResidentBindingCanPredateDiscardedActivationFence) {
  auto request = test::RenderRequest();
  request.blocks.erase(request.blocks.begin());
  request.blocks[0].resident = true;
  request.blocks[0].asset.reset();
  request.neighbor_reason = "neighbor_unavailable";
  const auto decoded =
      DecodeGaussianRenderRequest(EncodeGaussianRenderRequest(request));
  EXPECT_EQ(decoded.generation, 4u);
  EXPECT_EQ(decoded.blocks[0].target.generation, 3u);
}

TEST(RenderProtocol, ReplyHasOwnedPixelsMetricsAndExactEcho) {
  const auto request = test::RenderRequest();
  auto message = test::RenderReply(EncodeGaussianRenderRequest(request));
  const auto result = DecodeGaussianRenderReply(message, request);
  EXPECT_EQ(result.rgb.size(), 144u);
  EXPECT_EQ(result.joint.image_pixels, 48);
  ASSERT_TRUE(result.joint.rgb_psnr_db);
  EXPECT_NEAR(*result.joint.rgb_psnr_db, 13.979400086720375, 1e-9);
  auto changed = request;
  ++changed.map_sequence;
  EXPECT_THROW(DecodeGaussianRenderReply(message, changed), std::exception);
  changed = request;
  ++changed.blocks[0].asset->asset_id;
  EXPECT_THROW(DecodeGaussianRenderReply(message, changed), std::exception);
  message.body.pop_back();
  EXPECT_THROW(DecodeGaussianRenderReply(message, request), std::exception);
}

TEST(RenderProtocol, BoundsAndCameraRelationRejectCorruptPayload) {
  auto request = test::RenderRequest();
  auto message = EncodeGaussianRenderRequest(request);
  message.body.pop_back();
  EXPECT_THROW(DecodeGaussianRenderRequest(message), std::exception);
  message = EncodeGaussianRenderRequest(request);
  // Query tx no longer equals its primary body pose.
  std::fill(message.body.begin() + 24, message.body.begin() + 32, 0);
  EXPECT_THROW(DecodeGaussianRenderRequest(message), std::exception);
  request.frame_count = 513;
  EXPECT_THROW(EncodeGaussianRenderRequest(request), std::exception);
}

TEST(RenderProtocol, PublicRequestRejectsMissingOrContradictoryOmission) {
  auto request = test::RenderRequest();
  request.neighbor_reason = "neighbor_unavailable";
  EXPECT_THROW(ValidateGaussianRenderRequest(request), std::invalid_argument);
  request.neighbor_reason.clear();
  request.blocks.erase(request.blocks.begin());
  EXPECT_THROW(ValidateGaussianRenderRequest(request), std::invalid_argument);
}

TEST(RenderProtocol, PublicRequestRejectsZeroBindingGeneration) {
  auto request = test::RenderRequest();
  request.blocks.front().target.generation = 0;
  EXPECT_THROW(ValidateGaussianRenderRequest(request), std::invalid_argument);
}

TEST(RenderProtocol, RenderBoundaryUsesStrictRotationTolerance) {
  auto request = test::RenderRequest();
  // Valid under the legacy 1e-4 extrinsic tolerance, but not on render wire.
  request.blocks.front().target.submap_from_body.back().rotation(0, 0) += 2e-6;
  EXPECT_THROW(ValidateGaussianRenderRequest(request), std::invalid_argument);
}

TEST(RenderProtocol, AcceptedIdentityOwnsTheWholeSafeRequestHeader) {
  auto request = test::RenderRequest();
  const auto identity = GaussianRenderSourceIdentity(request);
  ASSERT_FALSE(identity.empty());
  ASSERT_EQ(identity.size() % 2, 0u);
  ASSERT_LE(identity.size(), 131072u);
  ASSERT_EQ(identity.find_first_not_of("0123456789abcdef"), std::string::npos);
  std::string text;
  for (std::size_t i = 0; i < identity.size(); i += 2)
    text.push_back(static_cast<char>(std::stoi(identity.substr(i, 2),
                                              nullptr, 16)));
  cv::FileStorage json(text, cv::FileStorage::READ | cv::FileStorage::MEMORY);
  EXPECT_EQ(static_cast<std::string>(json["type"]), "joint_render");
  EXPECT_EQ(static_cast<std::string>(json["job_id"]), "9007199254740993");
  EXPECT_EQ(static_cast<std::string>(
                json["blocks"][0]["asset"]["manifest_sha256"]),
            std::string(64, 'b'));
  request.blocks.front().asset->manifest_sha256 = std::string(64, 'c');
  EXPECT_NE(GaussianRenderSourceIdentity(request), identity);
}

TEST(RenderProtocol, SpatialWirePreservesNonadjacentSourcesAndSummary) {
  const auto request = test::SpatialRenderRequest();
  const auto message = EncodeGaussianRenderRequest(request);
  const auto decoded = DecodeGaussianRenderRequest(message);
  EXPECT_EQ(decoded.policy, GaussianRenderPolicy::kSpatial);
  EXPECT_EQ(decoded.blocks.front().content.submap_id, 0u);
  EXPECT_EQ(decoded.blocks.back().content.submap_id, 2u);
  EXPECT_EQ(decoded.blocks.front().render_metadata,
            request.blocks.front().render_metadata);
  EXPECT_EQ(decoded.candidate_count, 1u);
  EXPECT_EQ(decoded.candidate_pixels, 48u);
  EXPECT_EQ(message.body.size(), 640u);
  EXPECT_LT(message.header_json.size(), 65536u);
}

TEST(RenderProtocol, SpatialReplyCannotReplaceTheRetainedQueryCamera) {
  const auto request = test::SpatialRenderRequest();
  auto reply = test::RenderReply(EncodeGaussianRenderRequest(request));
  EXPECT_NO_THROW(DecodeGaussianRenderReply(reply, request));
  cv::FileStorage input(reply.header_json,
                        cv::FileStorage::READ | cv::FileStorage::MEMORY);
  reply.header_json = gaussian_mapper_io::Json([&](auto& out) {
    for (const auto& child : input.root()) {
      out << child.name();
      if (child.name() == "fx") out << 5.;
      else test::CopyJson(out, child);
    }
  });
  EXPECT_THROW(DecodeGaussianRenderReply(reply, request), std::exception);
}

TEST(RenderProtocol, CopiedSpatialIdentityRejectsSubNanounitChanges) {
  const auto request = test::SpatialRenderRequest();
  const auto encoded = EncodeGaussianRenderRequest(request);
  for (const auto* field : {"max_scale", "selection_seconds"}) {
    const double value = std::string(field) == "max_scale"
        ? .0300000005 : .0010000005;
    const auto ok = ChangedNumber(test::RenderReply(encoded), field, value);
    EXPECT_THROW(DecodeGaussianRenderReply(ok, request), std::exception);
    const auto oom =
        ChangedNumber(test::RenderReply(encoded, true), field, value);
    EXPECT_THROW(DecodeGaussianRenderError(oom, request), std::exception);
  }
}

TEST(RenderProtocol, CopiedSpatialExtrinsicRejectsTinyTranslationChange) {
  const auto request = test::SpatialRenderRequest();
  auto message = test::RenderReply(EncodeGaussianRenderRequest(request));
  cv::FileStorage input(message.header_json,
                        cv::FileStorage::READ | cv::FileStorage::MEMORY);
  message.header_json = gaussian_mapper_io::Json([&](auto& out) {
    for (const auto& child : input.root()) {
      out << child.name();
      if (child.name() == "camera_from_body" ||
          child.name() == "camera_from_parent") {
        out << "[";
        for (int i = 0; i < 16; ++i)
          out << static_cast<double>(child[i]) + (i == 3 ? 5e-10 : 0);
        out << "]";
      } else {
        test::CopyJson(out, child);
      }
    }
  });
  EXPECT_THROW(DecodeGaussianRenderReply(message, request), std::exception);
}

TEST(RenderProtocol, FutureBindingFailsSdkAndHeaderOnlyValidation) {
  auto request = test::SpatialRenderRequest();
  request.blocks.front().target.generation = request.generation + 1;
  EXPECT_THROW(ValidateGaussianRenderRequest(request), std::invalid_argument);
  auto message = EncodeGaussianRenderRequest(test::SpatialRenderRequest());
  cv::FileStorage input(message.header_json,
                        cv::FileStorage::READ | cv::FileStorage::MEMORY);
  message.header_json = gaussian_mapper_io::Json([&](auto& out) {
    for (const auto& child : input.root()) {
      out << child.name();
      if (child.name() == "generation") out << "2";
      else test::CopyJson(out, child);
    }
  });
  cv::FileStorage changed(message.header_json,
                          cv::FileStorage::READ | cv::FileStorage::MEMORY);
  EXPECT_THROW(ValidateGaussianRenderMessage(changed.root(), message.body),
               std::invalid_argument);
}

GaussianFreeCameraRequest FreeCamera() {
  GaussianFreeCameraRequest camera;
  camera.request_id = 7;
  camera.parent_frame = PoseFrame::kMap;
  camera.width = 4;
  camera.height = 3;
  camera.K << 4., 0., 1.5, 0., 4., 1., 0., 0., 1.;
  return camera;
}

TEST(FreeCameraProtocol, RequestChecksCalibrationAndSourceOrder) {
  const std::string session(32, 'a');
  auto camera = FreeCamera();
  const GaussianFreeCameraSource source{{session, 3, 2, 4}, 0, 7, {}};
  EXPECT_TRUE(IsValidGaussianFreeCameraRequest(camera));
  EXPECT_NO_THROW(EncodeGaussianMessage(
      EncodeFreeCameraRequest(session, 9, camera, 11, 2, {source})));
  EXPECT_THROW(EncodeGaussianMessage(EncodeFreeCameraRequest(
                   session, 9, camera, 11, 2, {source, source})),
               std::invalid_argument);
  camera.K(0, 1) = .5;
  EXPECT_FALSE(IsValidGaussianFreeCameraRequest(camera));
}

TEST(FreeCameraProtocol, ReplyRejectsAnUnknownSourceOrMismatchedEcho) {
  const std::string session(32, 'a');
  const auto camera = FreeCamera();
  const GaussianFreeCameraSource source{{session, 3, 2, 4}, 0, 7, {}};
  const auto response = [&](int id) {
    return GaussianMessage{
        gaussian_mapper_io::Json([&](auto& out) {
          gaussian_mapper_io::Base(out, "free_camera_ok", session, 2);
          out << "job_id" << "9" << "request_id" << "7" << "map_sequence"
              << "11" << "pose_version" << "2" << "parent_frame" << "map"
              << "width" << 4 << "height" << 3 << "selected_ids" << "["
              << std::to_string(id) << "]" << "gaussian_count" << 7
              << "covered_pixels" << 2 << "selection_seconds" << .004
              << "render_seconds" << .005 << "gpu_peak_allocated_bytes" << "64";
        }),
        std::vector<std::uint8_t>(36)};
  };
  std::string error;
  const auto result =
      DecodeFreeCameraReply(response(3), session, 9, camera, 11, 2, {source},
                            &error);
  EXPECT_EQ(result.selected_ids, std::vector<std::uint64_t>{3});
  EXPECT_THROW(DecodeFreeCameraReply(response(4), session, 9, camera, 11, 2,
                                     {source}, &error),
               std::invalid_argument);
  EXPECT_THROW(DecodeFreeCameraReply(response(3), session, 9, camera, 12, 2,
                                     {source}, &error),
               std::invalid_argument);
}

TEST(FreeCameraProtocol, OldRepliesCannotOverwritePostLoopResults) {
  GaussianFreeCameraResult result;
  result.camera = FreeCamera();
  result.map_sequence = 11;
  result.pose_version = 2;
  PoseFrontier poses;
  poses.version = 2;
  poses.parent_frame = PoseFrame::kMap;
  EXPECT_TRUE(IsCurrentFreeCameraReply(result, 11, poses, 6));
  EXPECT_FALSE(IsCurrentFreeCameraReply(result, 11, poses, 7));
  EXPECT_FALSE(IsCurrentFreeCameraReply(result, 12, poses, 6));
  ++poses.version;
  EXPECT_FALSE(IsCurrentFreeCameraReply(result, 11, poses, 6));
}

}  // namespace
}  // namespace livo_atlas
