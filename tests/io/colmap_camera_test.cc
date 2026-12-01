#include "livo_atlas/io/colmap_camera.h"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "livo_atlas/camera/pinhole_camera.h"
#include "livo_atlas/io/reconstruction_view.h"

namespace livo_atlas {
namespace {
CameraConfig Config() {
  return {"Pinhole", 12, 8, .5, 8, 10, 5, 3, {0, 0, 0, 0}};
}

Eigen::Matrix3d Rz90() {
  Eigen::Matrix3d rotation;
  rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  return rotation;
}

cv::Mat Image(int width, int height) {
  cv::Mat image(height, width, CV_8UC3);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x)
      image.at<cv::Vec3b>(y, x) = {static_cast<unsigned char>(10 + x),
                                   static_cast<unsigned char>(20 + y),
                                   static_cast<unsigned char>(30 + x + y)};
  }
  return image;
}

Keyframe Frame() {
  Keyframe frame;
  frame.timestamp = frame.cloud_timestamp = 1;
  frame.image_timestamp = 1;
  frame.odom_from_body = {Rz90(), Eigen::Vector3d(1, 2, 3)};
  frame.camera_from_odom =
      RigidTransform{Eigen::Matrix3d::Identity(), Eigen::Vector3d(-1, -2, -2)};
  frame.image = Image(6, 4);
  PointCloud::Ptr cloud(new PointCloud);
  Point point{};
  point.x = .5;
  point.z = 3;
  point.intensity = 7;
  cloud->push_back(point);
  frame.cloud = cloud;
  return frame;
}

TEST(ColmapCameraTest,
     PreservesTheObservedCameraPoseAndProjectsLiteralGeometry) {
  ColmapCamera camera(Config());
  const auto frame = Frame();
  const auto view = camera.MakeView(frame, frame.odom_from_body, 2000);
  EXPECT_EQ(camera.pinhole().width, 6);
  EXPECT_EQ(camera.pinhole().height, 4);
  EXPECT_EQ(camera.pinhole().scale, 1);
  EXPECT_EQ(camera.pinhole().fx, 4);
  EXPECT_EQ(camera.pinhole().fy, 5);
  EXPECT_EQ(camera.pinhole().cx, 3);
  EXPECT_EQ(camera.pinhole().cy, 2);
  EXPECT_TRUE(
      view.camera_from_parent.rotation.isApprox(Eigen::Matrix3d::Identity()));
  EXPECT_TRUE(view.camera_from_parent.translation.isApprox(
      Eigen::Vector3d(-1, -2, -2)));
  ASSERT_EQ(view.samples.size(), 1u);
  EXPECT_TRUE(view.samples[0].position.isApprox(Eigen::Vector3d(1, 2.5, 6)));
  EXPECT_TRUE(view.samples[0].pixel.isApprox(Eigen::Vector2d(3, 2.625)));
  EXPECT_EQ(view.samples[0].rgb, cv::Vec3b(35, 22, 13));
}

TEST(ColmapCameraTest, AppliesTheSameBodyCorrectionToTheCameraAndTheSeeds) {
  ColmapCamera camera(Config());
  const auto frame = Frame();
  RigidTransform optimized;
  optimized.translation << 10, 0, 0;
  const auto view = camera.MakeView(frame, optimized, 2000);
  EXPECT_TRUE(view.camera_from_parent.rotation.isApprox(Rz90()));
  EXPECT_TRUE(
      view.camera_from_parent.translation.isApprox(Eigen::Vector3d(0, -10, 1)));
  ASSERT_EQ(view.samples.size(), 1u);
  EXPECT_TRUE(view.samples[0].position.isApprox(Eigen::Vector3d(10.5, 0, 3)));
  EXPECT_TRUE(view.samples[0].pixel.isApprox(Eigen::Vector2d(3, 2.625)));
  EXPECT_EQ(view.samples[0].rgb, cv::Vec3b(35, 22, 13));
}

TEST(ColmapCameraTest, ReturnsOwnedImagesWithoutChangingTheInputCloudOrPixels) {
  const auto frame = Frame();
  const auto original = frame.image.clone();
  auto view =
      ColmapCamera(Config()).MakeView(frame, frame.odom_from_body, 2000);
  EXPECT_EQ(cv::norm(view.image, original, cv::NORM_INF), 0);
  ASSERT_NE(view.image.data, frame.image.data);
  view.image.setTo(cv::Scalar(0, 0, 0));
  EXPECT_EQ(cv::norm(frame.image, original, cv::NORM_INF), 0);
  EXPECT_EQ(frame.cloud->front().x, .5);
  EXPECT_EQ(frame.cloud->front().z, 3);
  EXPECT_EQ(frame.cloud->front().intensity, 7);
}

TEST(ColmapCameraTest, RectifiesAllPinholeCoefficientsEvenWhenK1IsZero) {
  auto config = Config();
  config.width = 32;
  config.height = 24;
  config.fx = 16;
  config.fy = 19;
  config.cx = 16;
  config.cy = 12;
  config.distortion = {0, .3, .04, -.03};
  auto frame = Frame();
  frame.image = Image(16, 12);
  for (int y = 0; y < frame.image.rows; ++y) {
    for (int x = 0; x < frame.image.cols; ++x)
      frame.image.at<cv::Vec3b>(y, x)[0] = (x + y) % 2 ? 255 : 0;
  }
  const cv::Mat intrinsics =
      (cv::Mat_<double>(3, 3) << 8, 0, 8, 0, 9.5, 6, 0, 0, 1);
  const cv::Mat distortion = (cv::Mat_<double>(4, 1) << 0, .3, .04, -.03);
  const cv::Mat target =
      (cv::Mat_<double>(3, 3) << 8, 0, 7.5, 0, 9.5, 5.5, 0, 0, 1);
  cv::Mat expected;
  cv::undistort(frame.image, expected, intrinsics, distortion, target);
  ASSERT_GT(cv::norm(expected, frame.image, cv::NORM_INF), 4);
  const auto view =
      ColmapCamera(config).MakeView(frame, frame.odom_from_body, 2000);
  EXPECT_LE(cv::norm(view.image, expected, cv::NORM_INF), 1);
}

TEST(ColmapCameraTest, RectifiesFisheyeIncludingTheOpticalAxis) {
  auto config = Config();
  config.model = "EquidistantCamera";
  config.distortion = {.1, -.02, .003, -.0004};
  auto frame = Frame();
  frame.odom_from_body = {};
  frame.camera_from_odom = RigidTransform{};
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  cloud->front().x = 0;
  frame.cloud = cloud;
  const cv::Mat intrinsics =
      (cv::Mat_<double>(3, 3) << 4, 0, 2.5, 0, 5, 1.5, 0, 0, 1);
  const cv::Mat distortion = (cv::Mat_<double>(4, 1) << .1, -.02, .003, -.0004);
  cv::Mat expected;
  cv::fisheye::undistortImage(frame.image, expected, intrinsics, distortion,
                              intrinsics, frame.image.size());
  const auto view =
      ColmapCamera(config).MakeView(frame, frame.odom_from_body, 2000);
  EXPECT_LE(cv::norm(view.image, expected, cv::NORM_INF), 1);
  ASSERT_EQ(view.samples.size(), 1u);
  EXPECT_TRUE(view.samples[0].pixel.isApprox(Eigen::Vector2d(3, 2)));
  EXPECT_EQ(view.samples[0].rgb, cv::Vec3b(35, 22, 13));
}

TEST(ColmapCameraTest, TruncatesScaledDimensionsWithoutScalingTwice) {
  auto config = Config();
  config.width = 11;
  config.height = 9;
  auto frame = Frame();
  frame.image = Image(5, 4);
  const auto view =
      ColmapCamera(config).MakeView(frame, frame.odom_from_body, 2000);
  EXPECT_EQ(view.image.cols, 5);
  EXPECT_EQ(view.image.rows, 4);
  ASSERT_EQ(view.samples.size(), 1u);
  EXPECT_TRUE(view.samples[0].pixel.isApprox(Eigen::Vector2d(2.5, 2.625)));
}

TEST(ColmapCameraTest,
     KeepsTheNearestVisiblePixelAndRejectsBordersAndBadDepth) {
  auto frame = Frame();
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  auto far = cloud->front();
  far.x = 1;
  far.z = 7;
  cloud->points.insert(cloud->points.begin(), far);
  auto outside = far;
  outside.x = 20;
  cloud->points.push_back(outside);
  auto behind = far;
  behind.z = -2;
  cloud->points.push_back(behind);
  auto border = far;
  border.x = 0;
  border.y = -2.25;
  border.z = 3;
  cloud->points.push_back(border);
  auto lateral = far;
  lateral.x = std::numeric_limits<float>::max();
  lateral.z = std::numeric_limits<float>::denorm_min();
  cloud->points.push_back(lateral);
  cloud->width = cloud->size();
  cloud->height = 1;
  frame.cloud = cloud;
  const auto view =
      ColmapCamera(Config()).MakeView(frame, frame.odom_from_body, 2000);
  ASSERT_EQ(view.samples.size(), 1u);
  EXPECT_TRUE(view.samples[0].position.isApprox(Eigen::Vector3d(1, 2.5, 6)));
}

TEST(ColmapCameraTest, SamplesInRasterOrderWithAnEnforcedPointLimit) {
  auto frame = Frame();
  frame.odom_from_body = {};
  frame.camera_from_odom = RigidTransform{};
  PointCloud::Ptr cloud(new PointCloud);
  for (float x : {1.f, -1.f, 0.f, -2.f}) {
    Point point{};
    point.x = x;
    point.z = 4;
    cloud->push_back(point);
  }
  frame.cloud = cloud;
  const ColmapCamera camera(Config());
  const auto one = camera.MakeView(frame, {}, 1);
  ASSERT_EQ(one.samples.size(), 1u);
  EXPECT_TRUE(one.samples[0].position.isApprox(Eigen::Vector3d(-2, 0, 4)));
  const auto two = camera.MakeView(frame, {}, 2);
  ASSERT_EQ(two.samples.size(), 2u);
  EXPECT_TRUE(two.samples[0].position.isApprox(Eigen::Vector3d(-2, 0, 4)));
  EXPECT_TRUE(two.samples[1].position.isApprox(Eigen::Vector3d(0, 0, 4)));
}

TEST(ColmapCameraTest, RejectsInvalidViewsLimitsAndOverflowingComposition) {
  ColmapCamera camera(Config());
  auto frame = Frame();
  EXPECT_THROW(camera.MakeView(frame, {}, 0), std::invalid_argument);
  EXPECT_THROW(camera.MakeView(frame, {}, UINT32_MAX), std::invalid_argument);
  frame.image = cv::Mat(4, 6, CV_8UC1);
  EXPECT_THROW(camera.MakeView(frame, {}, 1), std::invalid_argument);
  frame.image = Image(5, 4);
  EXPECT_THROW(camera.MakeView(frame, {}, 1), std::invalid_argument);
  frame = Frame();
  frame.camera_from_odom.reset();
  EXPECT_THROW(camera.MakeView(frame, {}, 1), std::invalid_argument);
  frame = Frame();
  frame.odom_from_body = {};
  frame.camera_from_odom = RigidTransform{};
  frame.odom_from_body.translation.setConstant(
      std::numeric_limits<double>::max());
  frame.camera_from_odom->translation.setConstant(
      std::numeric_limits<double>::max());
  EXPECT_THROW(camera.MakeView(frame, {}, 1), std::invalid_argument);
}

TEST(ColmapCameraTest,
     CentersOffsetCalibrationWithCornerBasedObservationPixels) {
  auto config = Config();
  config.cx = 4;
  config.cy = 2;
  auto frame = Frame();
  for (int y = 0; y < frame.image.rows; ++y) {
    for (int x = 0; x < frame.image.cols; ++x)
      frame.image.at<cv::Vec3b>(y, x)[0] = (x + y) % 2 ? 255 : 0;
  }
  const ColmapCamera camera(config);
  const auto view = camera.MakeView(frame, frame.odom_from_body, 2000);
  EXPECT_EQ(camera.pinhole().cx, 3);
  EXPECT_EQ(camera.pinhole().cy, 2);
  ASSERT_EQ(view.samples.size(), 1u);
  EXPECT_TRUE(view.samples[0].pixel.isApprox(Eigen::Vector2d(3, 2.625)));
  // OpenCV's target center is (2.5,1.5), a half-pixel shift from (2,1).
  const cv::Mat shift = (cv::Mat_<double>(2, 3) << 1, 0, .5, 0, 1, .5);
  cv::Mat expected;
  cv::warpAffine(frame.image, expected, shift, frame.image.size(),
                 cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  EXPECT_LE(cv::norm(view.image, expected, cv::NORM_INF), 1);
}

TEST(ColmapCameraTest,
     UsesOneRigidRepresentationForRoundedPosesAndBodyCorrections) {
  auto frame = Frame();
  frame.odom_from_body = {};
  frame.odom_from_body.rotation(0, 0) += 2e-7;
  frame.camera_from_odom = RigidTransform{};
  frame.camera_from_odom->rotation(0, 0) += 1e-7;
  auto optimized = frame.odom_from_body;
  optimized.translation << 10, 0, 0;
  const ColmapCamera camera(Config());
  const auto raw = camera.MakeView(frame, frame.odom_from_body, 2000);
  const auto view = camera.MakeView(frame, optimized, 2000);
  EXPECT_TRUE(view.camera_from_parent.rotation.isApprox(
      Eigen::Matrix3d::Identity(), 1e-12));
  EXPECT_TRUE(view.camera_from_parent.translation.isApprox(
      Eigen::Vector3d(-10, 0, 0), 1e-12));
  ASSERT_EQ(view.samples.size(), 1u);
  ASSERT_EQ(raw.samples.size(), 1u);
  EXPECT_TRUE(
      view.samples[0].position.isApprox(Eigen::Vector3d(10.5, 0, 3), 1e-12));
  EXPECT_TRUE(
      view.samples[0].pixel.isApprox(Eigen::Vector2d(11.0 / 3, 2), 1e-12));
  EXPECT_TRUE(view.samples[0].pixel.isApprox(raw.samples[0].pixel, 1e-12));
  EXPECT_EQ(frame.odom_from_body.rotation(0, 0), 1 + 2e-7);
  EXPECT_EQ(frame.camera_from_odom->rotation(0, 0), 1 + 1e-7);
}

PoseSnapshot RawPoses(const Keyframe& frame) {
  PoseSnapshot poses;
  poses.frame_count = 1;
  poses.poses.push_back({0, frame.odom_from_body});
  return poses;
}

TEST(ReconstructionViewTest, ProducesOwnedMaskedCameraDepthAndMetadata) {
  auto frame = Frame();
  frame.calibration_id = 8;
  frame.timestamp = 12.25;
  frame.cloud_timestamp = 12.2;
  frame.image_timestamp = 12.24;
  frame.inverse_exposure_time = .9;
  const auto result =
      MakeReconstructionView(Config(), frame, RawPoses(frame), {24, 1});
  EXPECT_EQ(result.keyframe_id, 0u);
  EXPECT_EQ(result.calibration_id, 8u);
  EXPECT_EQ(result.pose_version, 0u);
  EXPECT_EQ(result.frame_count, 1u);
  EXPECT_EQ(result.optimized_frame_count, 0u);
  EXPECT_EQ(result.parent_frame, PoseFrame::kOdom);
  EXPECT_DOUBLE_EQ(result.state_timestamp, 12.25);
  EXPECT_DOUBLE_EQ(result.cloud_timestamp, 12.2);
  EXPECT_DOUBLE_EQ(result.image_timestamp, 12.24);
  EXPECT_DOUBLE_EQ(result.inverse_exposure_time, .9);
  EXPECT_EQ(result.camera.model, "Pinhole");
  EXPECT_EQ(result.camera.width, 6);
  EXPECT_EQ(result.camera.height, 4);
  EXPECT_DOUBLE_EQ(result.camera.scale, 1);
  EXPECT_DOUBLE_EQ(result.camera.fx, 4);
  EXPECT_DOUBLE_EQ(result.camera.fy, 5);
  EXPECT_DOUBLE_EQ(result.camera.cx, 2.5);
  EXPECT_DOUBLE_EQ(result.camera.cy, 1.5);
  EXPECT_EQ(result.image_bgr.type(), CV_8UC3);
  EXPECT_EQ(result.image_mask.type(), CV_8UC1);
  EXPECT_EQ(result.depth_m.type(), CV_32FC1);
  EXPECT_EQ(result.depth_mask.type(), CV_8UC1);
  EXPECT_EQ(result.image_mask.at<unsigned char>(2, 3), 1);
  EXPECT_EQ(result.image_mask.at<unsigned char>(3, 5), 0);
  EXPECT_EQ(result.depth_mask.at<unsigned char>(2, 3), 1);
  EXPECT_FLOAT_EQ(result.depth_m.at<float>(2, 3), 4.0f);
  EXPECT_EQ(result.depth_mask.at<unsigned char>(0, 0), 0);
  EXPECT_FLOAT_EQ(result.depth_m.at<float>(0, 0), 0.0f);
  EXPECT_EQ(result.valid_depth_pixels, 1u);
  EXPECT_EQ(cv::countNonZero(result.depth_mask), 1);
  EXPECT_TRUE(result.camera_from_parent.rotation.isApprox(
      Eigen::Matrix3d::Identity(), 1e-12));
  EXPECT_TRUE(result.camera_from_parent.translation.isApprox(
      Eigen::Vector3d(-1, -2, -2), 1e-12));
}

TEST(ReconstructionViewTest, KeepsNearestDepthAndAllowsEmptyProjection) {
  auto frame = Frame();
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  auto far = cloud->front();
  far.x = 1;
  far.z = 7;
  cloud->points.insert(cloud->points.begin(), far);
  auto behind = far;
  behind.z = -10;
  cloud->push_back(behind);
  auto outside = far;
  outside.x = 100;
  cloud->push_back(outside);
  cloud->width = cloud->size();
  cloud->height = 1;
  frame.cloud = cloud;
  const auto result =
      MakeReconstructionView(Config(), frame, RawPoses(frame), {24, 4});
  EXPECT_EQ(result.valid_depth_pixels, 1u);
  EXPECT_FLOAT_EQ(result.depth_m.at<float>(2, 3), 4.0f);
  EXPECT_EQ(result.depth_mask.at<unsigned char>(2, 3), 1);

  cloud->clear();
  cloud->push_back(behind);
  const auto empty =
      MakeReconstructionView(Config(), frame, RawPoses(frame), {24, 1});
  EXPECT_EQ(empty.valid_depth_pixels, 0u);
  EXPECT_EQ(cv::countNonZero(empty.depth_mask), 0);
  EXPECT_EQ(cv::countNonZero(empty.depth_m), 0);
  EXPECT_GT(cv::countNonZero(empty.image_mask), 0);
}

TEST(ReconstructionViewTest, ResultDoesNotAliasSourcePixelsOrCloud) {
  auto frame = Frame();
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  frame.cloud = cloud;
  const auto result =
      MakeReconstructionView(Config(), frame, RawPoses(frame), {24, 1});
  const auto pixel = result.image_bgr.at<cv::Vec3b>(2, 3);
  EXPECT_NE(result.image_bgr.data, frame.image.data);
  EXPECT_NE(result.image_mask.data, result.depth_mask.data);
  frame.image.setTo(cv::Scalar(0, 0, 0));
  cloud->front().z = 100;
  EXPECT_EQ(result.image_bgr.at<cv::Vec3b>(2, 3), pixel);
  EXPECT_FLOAT_EQ(result.depth_m.at<float>(2, 3), 4.0f);
  EXPECT_EQ(result.depth_mask.at<unsigned char>(2, 3), 1);
}

TEST(ReconstructionViewTest, PoseVersionChangesCameraButNotLocalDepth) {
  const auto frame = Frame();
  const auto raw_poses = RawPoses(frame);
  auto corrected = raw_poses;
  corrected.version = 1;
  corrected.optimized_frame_count = 1;
  corrected.parent_frame = PoseFrame::kMap;
  corrected.poses[0].map_from_body = {};
  corrected.poses[0].map_from_body.translation << 10, 0, 0;
  const auto raw = MakeReconstructionView(Config(), frame, raw_poses, {24, 1});
  const auto map = MakeReconstructionView(Config(), frame, corrected, {24, 1});
  EXPECT_EQ(map.pose_version, 1u);
  EXPECT_EQ(map.optimized_frame_count, 1u);
  EXPECT_EQ(map.parent_frame, PoseFrame::kMap);
  EXPECT_TRUE(map.camera_from_parent.rotation.isApprox(Rz90(), 1e-12));
  EXPECT_TRUE(map.camera_from_parent.translation.isApprox(
      Eigen::Vector3d(0, -10, 1), 1e-12));
  EXPECT_EQ(cv::norm(map.depth_mask, raw.depth_mask, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(map.depth_m, raw.depth_m, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(map.image_bgr, raw.image_bgr, cv::NORM_INF), 0);
}

TEST(ReconstructionViewTest, PoseCorrectionKeepsDepthAtPixelBoundaries) {
  auto frame = Frame();
  frame.odom_from_body = {};
  frame.camera_from_odom = RigidTransform{};
  PointCloud::Ptr cloud(new PointCloud);
  Point near{};
  near.z = 4;
  cloud->push_back(near);
  Point other{};
  other.x = -.5;
  other.y = -.5;
  other.z = 8;
  cloud->push_back(other);
  frame.cloud = cloud;
  const CameraConfig camera = {"Pinhole", 6, 4, 1, 4, 5, 2.5, 1.5, {}};
  const auto raw_poses = RawPoses(frame);
  auto corrected = raw_poses;
  corrected.version = 1;
  corrected.optimized_frame_count = 1;
  corrected.parent_frame = PoseFrame::kMap;
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(.2, Eigen::Vector3d(1, 2, 3).normalized())
          .toRotationMatrix();
  const Eigen::Vector3d translation(10, 20, 30);
  corrected.poses[0].map_from_body = {rotation, translation};

  const auto raw = MakeReconstructionView(camera, frame, raw_poses, {24, 2});
  const auto map = MakeReconstructionView(camera, frame, corrected, {24, 2});
  ASSERT_EQ(raw.valid_depth_pixels, 2u);
  EXPECT_FLOAT_EQ(raw.depth_m.at<float>(2, 3), 4);
  EXPECT_FLOAT_EQ(raw.depth_m.at<float>(1, 2), 8);
  EXPECT_EQ(map.valid_depth_pixels, 2u);
  EXPECT_EQ(cv::norm(map.depth_mask, raw.depth_mask, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(map.depth_m, raw.depth_m, cv::NORM_INF), 0);
  EXPECT_TRUE(
      map.camera_from_parent.rotation.isApprox(rotation.transpose(), 1e-12));
  EXPECT_TRUE(map.camera_from_parent.translation.isApprox(
      -rotation.transpose() * translation, 1e-12));
}

TEST(ReconstructionViewTest, RejectsInvalidInputAndResourceLimits) {
  auto frame = Frame();
  auto poses = RawPoses(frame);
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {23, 1}),
               std::invalid_argument);
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {24, 0}),
               std::invalid_argument);
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {0, 1}),
               std::invalid_argument);
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  cloud->push_back(cloud->front());
  frame.cloud = cloud;
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {24, 1}),
               std::invalid_argument);
  frame = Frame();
  frame.id = 1;
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {24, 1}),
               std::invalid_argument);
  frame = Frame();
  poses.poses[0].map_from_body.translation.x() += .1;
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {24, 1}),
               std::invalid_argument);
  poses = RawPoses(frame);
  frame.image_timestamp.reset();
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {24, 1}),
               std::invalid_argument);
  frame = Frame();
  auto config = Config();
  config.fx = 0;
  EXPECT_THROW(MakeReconstructionView(config, frame, poses, {24, 1}),
               std::invalid_argument);
  frame.inverse_exposure_time = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(MakeReconstructionView(Config(), frame, poses, {24, 1}),
               std::invalid_argument);
}

TEST(ReconstructionViewTest, SupportsFisheyeAndRejectsUnrepresentableDepth) {
  auto config = Config();
  config.model = "EquidistantCamera";
  config.distortion = {.1, -.02, .003, -.0004};
  auto frame = Frame();
  frame.odom_from_body = {};
  frame.camera_from_odom = RigidTransform{};
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  cloud->front().x = 0;
  frame.cloud = cloud;
  const auto result =
      MakeReconstructionView(config, frame, RawPoses(frame), {24, 1});
  EXPECT_EQ(result.camera.model, "Pinhole");
  EXPECT_EQ(result.depth_mask.at<unsigned char>(2, 3), 1);
  EXPECT_FLOAT_EQ(result.depth_m.at<float>(2, 3), 3.0f);
  EXPECT_EQ(result.valid_depth_pixels, 1u);

  frame.camera_from_odom->translation.z() = 1e38;
  cloud->front().z = std::numeric_limits<float>::max();
  EXPECT_THROW(
      MakeReconstructionView(Config(), frame, RawPoses(frame), {24, 1}),
      std::overflow_error);
}

TEST(ReconstructionViewTest, ReportsMissingCloudSeparatelyFromLimits) {
  auto frame = Frame();
  const auto poses = RawPoses(frame);
  frame.cloud.reset();
  try {
    (void)MakeReconstructionView(Config(), frame, poses, {24, 1});
    FAIL() << "Expected a missing-cloud error";
  } catch (const std::invalid_argument& error) {
    EXPECT_STREQ(error.what(), "Missing keyframe cloud");
  }
}

TEST(ReconstructionViewTest, CameraConfigUsesOpenCvPixelCenters) {
  const auto frame = Frame();
  const auto view =
      MakeReconstructionView(Config(), frame, RawPoses(frame), {24, 1});
  const PinholeCamera camera(view.camera);
  const Eigen::Vector2d pixel = camera.Project(Eigen::Vector3d(0, .5, 4));
  EXPECT_NEAR(pixel.x(), 2.5, 1e-12);
  EXPECT_NEAR(pixel.y(), 2.125, 1e-12);
  EXPECT_EQ(static_cast<int>(std::floor(pixel.x() + .5)), 3);
  EXPECT_EQ(static_cast<int>(std::floor(pixel.y() + .5)), 2);
  EXPECT_FLOAT_EQ(view.depth_m.at<float>(2, 3), 4.0f);
}

}  // namespace
}  // namespace livo_atlas
