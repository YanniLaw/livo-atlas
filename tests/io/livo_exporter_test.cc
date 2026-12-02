#include "livo_atlas/io/livo_exporter.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <opencv2/core.hpp>
#include <sstream>
#include <stdexcept>
#include <vector>

#ifdef __linux__
#include <fcntl.h>
#include <poll.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <opencv2/imgcodecs.hpp>

#include "livo_atlas/io/dataset_metadata.h"

namespace livo_atlas {
namespace {

namespace fs = std::filesystem;

std::vector<std::vector<double>> ReadRows(const fs::path& path) {
  std::ifstream input(path);
  std::vector<std::vector<double>> rows;
  std::string line;
  while (std::getline(input, line)) {
    std::istringstream stream(line);
    std::vector<double> row;
    double value;
    while (stream >> value) row.push_back(value);
    if (!row.empty()) rows.push_back(row);
  }
  return rows;
}

std::string ReadFile(const fs::path& path) {
  std::ifstream stream(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(stream), {});
}

class LivoExporterTest : public testing::Test {
 protected:
  void SetUp() override {
    const auto id = std::chrono::steady_clock::now().time_since_epoch().count();
    root_ = fs::temp_directory_path() / ("livo_writer_" + std::to_string(id));
    ASSERT_TRUE(fs::create_directory(root_));
    options_.directory = root_ / "output";
    options_.mode = FrontendMode::kLidarOnly;
    options_.calibration.camera = {"Pinhole", 32, 24, 1.0, 10, 12, 16, 12, {}};
  }

  void TearDown() override { fs::remove_all(root_); }

  FrontendResult Result(UpdateKind kind = UpdateKind::kLidarOnly) {
    FrontendResult result;
    result.kind = kind;
    result.updated = true;
    result.timestamp = 100.25;
    result.relative_time = 0.25;
    result.prediction.pos_end << 1, 2, 3;
    result.estimate.pos_end << 2, 3, 4;
    PointCloud::Ptr cloud(new PointCloud);
    Point point;
    point.x = 1;
    point.y = 2;
    point.z = 3;
    point.intensity = 4;
    cloud->push_back(point);
    result.world_cloud = cloud;
    result.undistorted_cloud = cloud;
    if (kind == UpdateKind::kVisual) {
      const auto& camera = options_.calibration.camera;
      result.color_image =
          cv::Mat(static_cast<int>(camera.height * camera.scale),
                  static_cast<int>(camera.width * camera.scale), CV_8UC3,
                  cv::Scalar(7, 8, 9));
    }
    return result;
  }

  ColoredCloud::Ptr Colors() {
    ColoredCloud::Ptr cloud(new ColoredCloud);
    pcl::PointXYZRGB point(std::uint8_t{10}, std::uint8_t{20},
                           std::uint8_t{30});
    point.x = 1;
    point.y = 2;
    point.z = 3;
    cloud->push_back(point);
    return cloud;
  }

  fs::path root_;
  ExportOptions options_;
};

TEST_F(LivoExporterTest, FailedUpdateWritesOnlyPrediction) {
  LivoExporter writer(options_);
  auto result = Result();
  result.updated = false;
  writer.Write(result, {});
  writer.Finish();
  const auto pre = ReadRows(options_.directory / "mat_pre.txt");
  ASSERT_EQ(pre.size(), 1);
  ASSERT_EQ(pre[0].size(), 19);
  EXPECT_DOUBLE_EQ(pre[0][0], 0.25);
  EXPECT_DOUBLE_EQ(pre[0][4], 1);
  EXPECT_TRUE(ReadRows(options_.directory / "mat_out.txt").empty());
}

TEST_F(LivoExporterTest, WritesSensorTrajectoryPosteriorAndImuMeans) {
  options_.trajectory = true;
  LivoExporter writer(options_);
  auto result = Result();
  result.imu_initialized = true;
  result.imu_diagnostics.push_back({0.125, {1, 2, 3}, {4, 5, 6}});
  writer.Write(result, Colors());
  writer.Finish();
  const auto trajectory = ReadRows(options_.directory / "result/01.txt");
  ASSERT_EQ(trajectory.size(), 1);
  EXPECT_EQ(trajectory[0], (std::vector<double>{100.25, 2, 3, 4, 0, 0, 0, 1}));
  const auto posterior = ReadRows(options_.directory / "mat_out.txt");
  ASSERT_EQ(posterior.size(), 1);
  ASSERT_EQ(posterior[0].size(), 20);
  EXPECT_DOUBLE_EQ(posterior[0][4], 2);
  EXPECT_DOUBLE_EQ(posterior[0].back(), 1);
  const auto imu = ReadRows(options_.directory / "imu.txt");
  ASSERT_EQ(imu.size(), 1);
  EXPECT_EQ(imu[0], (std::vector<double>{0.125, 1, 2, 3, 4, 5, 6}));
}

TEST_F(LivoExporterTest, OpensImuLogAtInitializationCompletion) {
  LivoExporter writer(options_);
  auto result = Result();
  result.updated = false;
  writer.Write(result, {});
  EXPECT_FALSE(fs::exists(options_.directory / "imu.txt"));
  result.imu_initialized = true;
  writer.Write(result, {});
  writer.Finish();
  EXPECT_TRUE(fs::exists(options_.directory / "imu.txt"));
}

TEST_F(LivoExporterTest, NegativeIntervalWritesAllPlainPointsOnlyAtFinish) {
  options_.pcd = true;
  LivoExporter writer(options_);
  writer.Write(Result(), Colors());
  EXPECT_FALSE(fs::exists(options_.directory / "pcd/all_raw_points.pcd"));
  writer.Finish();
  PointCloud cloud;
  ASSERT_EQ(
      pcl::io::loadPCDFile(
          (options_.directory / "pcd/all_raw_points.pcd").string(), cloud),
      0);
  ASSERT_EQ(cloud.size(), 1);
  EXPECT_FLOAT_EQ(cloud[0].x, 1);
  EXPECT_FLOAT_EQ(cloud[0].intensity, 4);
  const auto poses = ReadRows(options_.directory / "pcd/lidar_poses.txt");
  ASSERT_EQ(poses.size(), 1);
  EXPECT_EQ(poses[0], (std::vector<double>{100.25, 2, 3, 4, 0, 0, 0, 1}));
}

TEST_F(LivoExporterTest, PositiveIntervalPreservesPartialTailBehavior) {
  options_.pcd = true;
  options_.pcd_interval = 2;
  LivoExporter writer(options_);
  auto result = Result();
  writer.Write(result, Colors());
  EXPECT_FALSE(fs::exists(options_.directory / "pcd/100.250000.pcd"));
  result.timestamp = 100.5;
  writer.Write(result, Colors());
  result.timestamp = 100.75;
  writer.Write(result, Colors());
  writer.Finish();
  PointCloud cloud;
  ASSERT_EQ(pcl::io::loadPCDFile(
                (options_.directory / "pcd/100.500000.pcd").string(), cloud),
            0);
  EXPECT_EQ(cloud.size(), 2);
  EXPECT_FALSE(fs::exists(options_.directory / "pcd/100.750000.pcd"));
  EXPECT_FALSE(fs::exists(options_.directory / "pcd/all_raw_points.pcd"));
}

TEST_F(LivoExporterTest, BodyPcdUsesImuFromLidarAndForcesSingleScan) {
  options_.pcd = true;
  options_.pcd_type = 1;
  options_.calibration.imu_from_lidar.rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  options_.calibration.imu_from_lidar.translation << 1, 2, 3;
  LivoExporter writer(options_);
  writer.Write(Result(), Colors());
  writer.Finish();
  PointCloud cloud;
  ASSERT_EQ(pcl::io::loadPCDFile(
                (options_.directory / "pcd/100.250000.pcd").string(), cloud),
            0);
  ASSERT_EQ(cloud.size(), 1);
  EXPECT_FLOAT_EQ(cloud[0].x, -1);
  EXPECT_FLOAT_EQ(cloud[0].y, 3);
  EXPECT_FLOAT_EQ(cloud[0].z, 6);
  EXPECT_FLOAT_EQ(cloud[0].intensity, 4);
}

TEST_F(LivoExporterTest, ImageCadenceWritesRawPixelsAndVisualPose) {
  options_.images = true;
  options_.image_interval = 2;
  LivoExporter writer(options_);
  auto result = Result(UpdateKind::kVisual);
  result.color_image = cv::Mat(2, 3, CV_8UC3, cv::Scalar(11, 22, 33));
  result.tracking_image = cv::Mat(2, 3, CV_8UC3, cv::Scalar(44, 55, 66));
  writer.Write(result, Colors());
  EXPECT_FALSE(fs::exists(options_.directory / "image/100.250000.png"));
  result.timestamp = 100.5;
  writer.Write(result, Colors());
  writer.Finish();
  const auto image =
      cv::imread((options_.directory / "image/100.500000.png").string());
  ASSERT_FALSE(image.empty());
  EXPECT_EQ(image.at<cv::Vec3b>(0, 0), cv::Vec3b(11, 22, 33));
  const auto poses = ReadRows(options_.directory / "image/image_poses.txt");
  ASSERT_EQ(poses.size(), 1);
  EXPECT_EQ(poses[0], (std::vector<double>{100.5, 2, 3, 4, 0, 0, 0, 1}));
}

TEST_F(LivoExporterTest, ColmapImageUsesExistingCameraUndistortion) {
  options_.colmap = true;
  LivoExporter writer(options_);
  const auto result = Result(UpdateKind::kVisual);
  writer.Write(result, Colors());
  writer.Finish();
  const auto image =
      cv::imread((options_.directory / "Colmap/images/00001.png").string());
  ASSERT_FALSE(image.empty());
  EXPECT_EQ(image.size(), result.color_image.size());
  EXPECT_EQ(cv::norm(image, result.color_image, cv::NORM_INF), 0);
}

TEST_F(LivoExporterTest, ColmapUsesCameraFromWorldAndPerInstanceImageIds) {
  options_.colmap = true;
  options_.calibration.camera.scale = 0.5;
  auto result = Result(UpdateKind::kVisual);
  result.camera_from_world_rotation = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5);
  result.camera_from_world_translation << 7, 8, 9;
  for (const auto& name : {"first", "second"}) {
    options_.directory = root_ / name;
    LivoExporter writer(options_);
    writer.Write(result, Colors());
    writer.Finish();
    EXPECT_TRUE(fs::exists(options_.directory / "Colmap/images/00001.png"));
    EXPECT_FALSE(fs::exists(options_.directory / "Colmap/images/00002.png"));
    const auto poses =
        ReadRows(options_.directory / "Colmap/sparse/0/images.txt");
    ASSERT_EQ(poses.size(), 2);
    EXPECT_EQ(poses[0],
              (std::vector<double>{1, 0.5, 0.5, 0.5, 0.5, 7, 8, 9, 1, 1}));
    // The final numeric 1 is the parsed prefix of the filename 00001.png.
    const auto camera =
        ReadRows(options_.directory / "Colmap/sparse/0/cameras.txt");
    ASSERT_EQ(camera.size(), 1);
    std::ifstream camera_file(options_.directory /
                              "Colmap/sparse/0/cameras.txt");
    std::string text((std::istreambuf_iterator<char>(camera_file)), {});
    EXPECT_NE(text.find("1 PINHOLE 16 12 5.000000 6.000000 8.000000 6.000000"),
              std::string::npos);
  }
}

TEST_F(LivoExporterTest, ColoredEofWritesDownsampleAndColmapPoints) {
  options_.pcd = true;
  options_.colmap = true;
  options_.mode = FrontendMode::kLidarInertialVisual;
  LivoExporter writer(options_);
  writer.Write(Result(UpdateKind::kVisual), Colors());
  writer.Finish();
  ColoredCloud cloud;
  ASSERT_EQ(
      pcl::io::loadPCDFile(
          (options_.directory / "pcd/all_downsampled_points.pcd").string(),
          cloud),
      0);
  ASSERT_EQ(cloud.size(), 1);
  EXPECT_EQ(cloud[0].r, 10);
  EXPECT_EQ(cloud[0].g, 20);
  EXPECT_EQ(cloud[0].b, 30);
  const auto points =
      ReadRows(options_.directory / "Colmap/sparse/0/points3D.txt");
  ASSERT_EQ(points.size(), 1);
  EXPECT_EQ(points[0], (std::vector<double>{0, 1, 2, 3, 10, 20, 30, 0}));
}

TEST_F(LivoExporterTest, DebugImagesAreWrittenOutsideTheFrontend) {
  LivoExporter writer(options_);
  auto result = Result();
  result.debug_images.push_back(
      {"7_0_normal.png", cv::Mat(2, 3, CV_8UC1, cv::Scalar(42))});
  writer.Write(result, Colors());
  writer.Finish();
  const auto image = cv::imread(
      (options_.directory / "ref_cur_combine/7_0_normal.png").string(),
      cv::IMREAD_GRAYSCALE);
  ASSERT_FALSE(image.empty());
  EXPECT_EQ(image.at<unsigned char>(0, 0), 42);
}

TEST_F(LivoExporterTest, DebugImageExtensionSelectsTheEncodedFormat) {
  LivoExporter writer(options_);
  auto result = Result();
  const cv::Mat image(8, 10, CV_8UC3, cv::Scalar(40, 80, 120));
  result.debug_images.push_back({"color.jpg", image(cv::Rect(1, 2, 6, 4))});
  writer.Write(result, Colors());
  writer.Finish();
  const auto path = options_.directory / "ref_cur_combine/color.jpg";
  std::ifstream input(path, std::ios::binary);
  unsigned char header[3]{};
  input.read(reinterpret_cast<char*>(header), sizeof(header));
  ASSERT_TRUE(input.good());
  EXPECT_EQ(header[0], 0xff);
  EXPECT_EQ(header[1], 0xd8);
  EXPECT_EQ(header[2], 0xff);
  const auto decoded = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
  EXPECT_EQ(decoded.size(), cv::Size(6, 4));
  EXPECT_EQ(decoded.type(), CV_8UC3);
}

TEST_F(LivoExporterTest, DebugImageEncodingFailureReportsThePath) {
  LivoExporter writer(options_);
  auto result = Result();
  result.debug_images.push_back(
      {"unsupported.invalid", cv::Mat(2, 3, CV_8UC1, cv::Scalar(42))});
  const auto path = options_.directory / "ref_cur_combine/unsupported.invalid";
  try {
    writer.Write(result, Colors());
    FAIL() << "Expected an unsupported image format to fail";
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string(error.what()).find(path.string()), std::string::npos);
  }
  EXPECT_FALSE(fs::exists(path));
  EXPECT_THROW(writer.Write(result, Colors()), std::logic_error);
  EXPECT_THROW(writer.Finish(), std::runtime_error);
}

TEST_F(LivoExporterTest, AsyncProductsOwnSnapshotsAndMatchSynchronousFiles) {
  options_.mode = FrontendMode::kLidarInertialVisual;
  options_.trajectory = options_.pcd = options_.images = options_.colmap = true;
  options_.image_interval = 2;
  auto async_options = options_;
  async_options.directory = root_ / "async";
  async_options.async_products = true;
  LivoExporter synchronous(options_);
  LivoExporter asynchronous(async_options);
  const auto colors = Colors();
  for (int i = 0; i < 2; ++i) {
    auto lidar = Result(UpdateKind::kLidarInertial);
    lidar.timestamp += i;
    synchronous.Write(lidar, colors);
    asynchronous.Write(lidar, colors);
    auto visual = Result(UpdateKind::kVisual);
    visual.timestamp = lidar.timestamp + 0.125;
    cv::Mat debug(6, 8, CV_8UC1, cv::Scalar(42 + i));
    visual.debug_images.push_back(
        {std::to_string(i) + ".png", debug(cv::Rect(1, 2, 4, 3))});
    synchronous.Write(visual, colors);
    asynchronous.Write(visual, colors);
    visual.color_image.setTo(0);
    debug.setTo(0);
    colors->points[0].x += 2;
  }
  synchronous.Finish();
  asynchronous.Finish();
  int file_count = 0;
  for (const auto& entry :
       fs::recursive_directory_iterator(options_.directory)) {
    if (!entry.is_regular_file()) continue;
    ++file_count;
    const auto relative = fs::relative(entry.path(), options_.directory);
    const auto path = async_options.directory / relative;
    ASSERT_TRUE(fs::is_regular_file(path)) << relative;
    EXPECT_EQ(ReadFile(path), ReadFile(entry.path())) << relative;
  }
  const auto async_files = std::count_if(
      fs::recursive_directory_iterator(async_options.directory),
      fs::recursive_directory_iterator(),
      [](const auto& entry) { return entry.is_regular_file(); });
  EXPECT_EQ(async_files, file_count + 1);
  const auto status = dataset_metadata::ReadYaml(async_options.directory /
                                                 "product_export.yml");
  EXPECT_EQ(dataset_metadata::String(status["status"]), "complete");
  EXPECT_EQ(dataset_metadata::Id(status["submitted_jobs"]), 4u);
  EXPECT_EQ(dataset_metadata::Id(status["written_jobs"]), 4u);
}

TEST_F(LivoExporterTest, AsyncWriteFailurePreservesFrontendDiagnostics) {
  options_.async_products = options_.trajectory = true;
  LivoExporter writer(options_);
  auto result = Result();
  result.debug_images.push_back(
      {"unsupported.invalid", cv::Mat(2, 3, CV_8UC1, cv::Scalar(42))});
  writer.Write(result, Colors());
  result.timestamp += 1;
  result.debug_images[0].name = "after_failure.png";
  writer.Write(result, Colors());
  writer.Finish();
  EXPECT_FALSE(
      fs::exists(options_.directory / "ref_cur_combine/after_failure.png"));
  EXPECT_EQ(ReadRows(options_.directory / "result/01.txt").size(), 2u);
  EXPECT_EQ(ReadRows(options_.directory / "mat_out.txt").size(), 2u);
  const auto status =
      dataset_metadata::ReadYaml(options_.directory / "product_export.yml");
  EXPECT_EQ(dataset_metadata::String(status["status"]), "incomplete");
  EXPECT_GE(dataset_metadata::Id(status["discarded_jobs"]), 1u);
  EXPECT_NE(dataset_metadata::String(status["reason"])
                .find("unsupported.invalid"),
            std::string::npos);
}

TEST_F(LivoExporterTest, AsyncSetupFailurePreservesFrontendDiagnostics) {
  options_.async_products = options_.images = true;
  fs::create_directories(options_.directory);
  std::ofstream(options_.directory / "image") << "blocking file";
  LivoExporter writer(options_);
  writer.Write(Result(), Colors());
  writer.Finish();
  EXPECT_EQ(ReadRows(options_.directory / "mat_out.txt").size(), 1u);
  const auto status =
      dataset_metadata::ReadYaml(options_.directory / "product_export.yml");
  EXPECT_EQ(dataset_metadata::String(status["status"]), "incomplete");
  EXPECT_NE(dataset_metadata::String(status["reason"]).find("image_poses.txt"),
            std::string::npos);
}

TEST_F(LivoExporterTest, AsyncRejectsProductsLargerThanTheBudget) {
  options_.async_products = options_.images = true;
  options_.max_pending_product_mib = 1;
  LivoExporter writer(options_);
  auto result = Result(UpdateKind::kVisual);
  result.color_image = cv::Mat(1024, 1024, CV_8UC3, cv::Scalar(1, 2, 3));
  writer.Write(result, Colors());
  writer.Finish();
  EXPECT_FALSE(fs::exists(options_.directory / "image/100.250000.png"));
  EXPECT_EQ(ReadRows(options_.directory / "mat_out.txt").size(), 1u);
  const auto status =
      dataset_metadata::ReadYaml(options_.directory / "product_export.yml");
  EXPECT_EQ(dataset_metadata::String(status["status"]), "incomplete");
  EXPECT_EQ(dataset_metadata::Id(status["submitted_jobs"]), 0u);
  EXPECT_EQ(dataset_metadata::Id(status["peak_pending_bytes"]), 0u);
}

TEST_F(LivoExporterTest, AsyncPcdFinishFailureIsReportedAsIncomplete) {
  options_.async_products = options_.pcd = true;
  options_.colmap = true;
  LivoExporter writer(options_);
  writer.Write(Result(), Colors());
  fs::create_directory(options_.directory / "pcd/all_raw_points.pcd");
  writer.Finish();
  EXPECT_EQ(ReadRows(options_.directory / "mat_out.txt").size(), 1u);
  EXPECT_NE(ReadFile(options_.directory / "Colmap/sparse/0/images.txt")
                .find("# Image list"),
            std::string::npos);
  const auto status =
      dataset_metadata::ReadYaml(options_.directory / "product_export.yml");
  EXPECT_EQ(dataset_metadata::String(status["status"]), "incomplete");
  EXPECT_EQ(dataset_metadata::Id(status["written_jobs"]), 1u);
  EXPECT_NE(dataset_metadata::String(status["reason"])
                .find("all_raw_points.pcd"),
            std::string::npos);
}

TEST_F(LivoExporterTest, AsyncBudgetIncludesTheJobBlockedOnDisk) {
#ifdef __linux__
  const auto check = [&] {
    options_.async_products = options_.images = options_.pcd = true;
    options_.mode = FrontendMode::kLidarInertialVisual;
    options_.max_pending_product_mib = 2;
    LivoExporter writer(options_);
    auto result = Result(UpdateKind::kVisual);
    result.color_image = cv::Mat(512, 512, CV_8UC3);
    cv::RNG random(461);
    random.fill(result.color_image, cv::RNG::UNIFORM, 0, 256);
    std::vector<unsigned char> encoded;
    ASSERT_TRUE(cv::imencode(".png", result.color_image, encoded));
    const auto fifo = options_.directory / "image/100.250000.png";
    ASSERT_EQ(mkfifo(fifo.c_str(), 0600), 0);
    const int reader = open(fifo.c_str(), O_RDONLY | O_NONBLOCK);
    ASSERT_GE(reader, 0);
    ASSERT_EQ(fcntl(reader, F_SETPIPE_SZ, 4096), 4096);
    ASSERT_GT(encoded.size(), 4096u);

    // Observe the worker mid-write, while it is waiting for the reader.
    const auto colors = Colors();
    writer.Write(result, colors);
    pollfd pipe{reader, POLLIN, 0};
    EXPECT_EQ(poll(&pipe, 1, 5000), 1);
    EXPECT_NE(pipe.revents & POLLIN, 0);
    result.timestamp = 100.5;
    cv::Mat debug(2, 3, CV_8UC1, cv::Scalar(42));
    result.debug_images.push_back({"queued.png", debug});
    writer.Write(result, colors);
    const cv::Mat original = result.color_image.clone();
    result.color_image.setTo(0);
    debug.setTo(0);
    colors->points[0].x = 7;
    result.timestamp = 100.75;
    writer.Write(result, colors);
    EXPECT_EQ(fcntl(reader, F_SETFL, 0), 0);
    std::vector<unsigned char> received(encoded.size());
    std::size_t received_bytes = 0;
    while (received_bytes < received.size()) {
      const auto count = read(reader, received.data() + received_bytes,
                              received.size() - received_bytes);
      if (count <= 0) break;
      received_bytes += count;
    }
    writer.Finish();
    EXPECT_EQ(close(reader), 0);
    EXPECT_EQ(received, encoded);

    const auto image =
        cv::imread((options_.directory / "image/100.500000.png").string());
    ASSERT_FALSE(image.empty());
    EXPECT_EQ(cv::norm(image, original, cv::NORM_INF), 0);
    const auto saved_debug = cv::imread(
        (options_.directory / "ref_cur_combine/queued.png").string(),
        cv::IMREAD_GRAYSCALE);
    ASSERT_FALSE(saved_debug.empty());
    EXPECT_EQ(saved_debug.at<unsigned char>(0, 0), 42);
    ColoredCloud saved_cloud;
    const auto cloud_path = options_.directory / "pcd/all_raw_points.pcd";
    ASSERT_EQ(pcl::io::loadPCDFile(cloud_path.string(), saved_cloud), 0);
    ASSERT_EQ(saved_cloud.size(), 2u);
    EXPECT_FLOAT_EQ(saved_cloud[0].x, 1);
    EXPECT_FLOAT_EQ(saved_cloud[1].x, 1);
    EXPECT_FALSE(fs::exists(options_.directory / "image/100.750000.png"));
    const auto poses = ReadRows(options_.directory / "image/image_poses.txt");
    EXPECT_EQ(poses.size(), 2u);
    EXPECT_EQ(ReadRows(options_.directory / "mat_out.txt").size(), 3u);
    const auto status =
        dataset_metadata::ReadYaml(options_.directory / "product_export.yml");
    EXPECT_EQ(dataset_metadata::String(status["status"]), "incomplete");
    EXPECT_EQ(dataset_metadata::Id(status["submitted_jobs"]), 2u);
    EXPECT_EQ(dataset_metadata::Id(status["written_jobs"]), 2u);
    const auto peak = dataset_metadata::Id(status["peak_pending_bytes"]);
    EXPECT_GE(peak, 2u * 512 * 512 * 3);
    EXPECT_LE(peak, 2u * 1024 * 1024);
  };
  // Re-exec so the child starts with fresh OpenCV and C++ runtime locks.
  testing::FLAGS_gtest_death_test_style = "threadsafe";
  ASSERT_EXIT(
      {
        alarm(10);
        check();
        fs::remove_all(root_);
        _exit(HasFailure() ? 1 : 0);
      },
      testing::ExitedWithCode(0), "");
#else
  GTEST_SKIP() << "Requires a Linux FIFO";
#endif
}

TEST_F(LivoExporterTest, ReportsPngCloseFailureAndKeepsTheWriterFailed) {
#ifdef __linux__
  options_.images = true;
  options_.calibration.camera = {"Pinhole", 24, 24, 1, 12, 12, 11.5, 11.5, {}};
  auto result = Result(UpdateKind::kVisual);
  cv::RNG random(123);
  random.fill(result.color_image, cv::RNG::UNIFORM, 0, 256);
  auto control = options_;
  control.directory = root_ / "unrestricted";
  {
    LivoExporter writer(control);
    writer.Write(result, Colors());
    writer.Finish();
  }
  const auto name = "image/100.250000.png";
  ASSERT_GT(fs::file_size(control.directory / name), 1500u);
  const auto image = cv::imread((control.directory / name).string());
  ASSERT_FALSE(image.empty());
  EXPECT_EQ(cv::norm(image, result.color_image, cv::NORM_INF), 0);
  LivoExporter writer(options_);
  cv::setNumThreads(1);
  const auto child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    std::signal(SIGXFSZ, SIG_IGN);
    const rlimit limit{1500, 1500};
    if (setrlimit(RLIMIT_FSIZE, &limit) != 0) _exit(3);
    try {
      writer.Write(result, Colors());
    } catch (const std::runtime_error& error) {
      const auto path = options_.directory / name;
      if (std::string(error.what()).find(path.string()) == std::string::npos)
        _exit(4);
      try {
        writer.Write(result, Colors());
        _exit(5);
      } catch (const std::logic_error&) {
      }
      try {
        writer.Finish();
        _exit(6);
      } catch (const std::runtime_error&) {
      }
      _exit(0);
    }
    _exit(2);
  }
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_TRUE(ReadRows(options_.directory / "image/image_poses.txt").empty());
#else
  GTEST_SKIP() << "RLIMIT_FSIZE fault injection requires Linux";
#endif
}

TEST_F(LivoExporterTest, FinishIsIdempotentAndRejectsFurtherWrites) {
  LivoExporter writer(options_);
  writer.Write(Result(), Colors());
  writer.Finish();
  EXPECT_NO_THROW(writer.Finish());
  EXPECT_THROW(writer.Write(Result(), Colors()), std::logic_error);
}

TEST_F(LivoExporterTest, InvalidOptionsNeverCreateOutputDirectories) {
  std::vector<ExportOptions> invalid;
  auto add = [&](const ExportOptions& options) { invalid.push_back(options); };
  auto options = options_;
  options.directory.clear();
  add(options);
  for (const auto& name : {"", ".", "..", "../bad", "a/b", "a\\b"}) {
    options = options_;
    options.sequence_name = name;
    add(options);
  }
  options = options_;
  options.images = true;
  options.image_interval = 0;
  add(options);
  options = options_;
  options.pcd = true;
  options.pcd_interval = 0;
  add(options);
  options.pcd_interval = -1;
  options.pcd_type = 2;
  add(options);
  options.pcd_type = 0;
  options.voxel_size = std::numeric_limits<double>::quiet_NaN();
  add(options);
  options = options_;
  options.colmap = true;
  options.calibration.camera.model = "Equidistant";
  add(options);
  for (const auto& invalid_options : invalid) {
    EXPECT_THROW(LivoExporter writer(invalid_options), std::invalid_argument);
    EXPECT_FALSE(fs::exists(options_.directory));
  }
}

TEST_F(LivoExporterTest, ColmapRejectsInvalidCameraCalibration) {
  options_.colmap = true;
  const auto valid = options_.calibration.camera;
  for (int variant = 0; variant < 6; ++variant) {
    options_.calibration.camera = valid;
    auto& camera = options_.calibration.camera;
    if (variant == 0) camera.width = 0;
    if (variant == 1) camera.scale = std::numeric_limits<double>::quiet_NaN();
    if (variant == 2) camera.scale = std::numeric_limits<double>::infinity();
    if (variant == 3) camera.scale = 1e100;
    if (variant == 4) camera.fx = 0;
    if (variant == 5)
      camera.distortion[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(ValidateExportOptions(options_), std::invalid_argument);
    EXPECT_FALSE(fs::exists(options_.directory));
  }
}

TEST_F(LivoExporterTest, InvalidColmapCameraPreservesExistingOutput) {
  options_.colmap = true;
  options_.pcd = true;
  options_.calibration.camera.width = 0;
  const std::vector<fs::path> files = {"mat_pre.txt", "mat_out.txt",
                                       "Colmap/images/keep.txt",
                                       "Colmap/sparse/0/keep.txt"};
  for (const auto& file : files) {
    const auto path = options_.directory / file;
    fs::create_directories(path.parent_path());
    std::ofstream(path) << "original";
  }
  EXPECT_THROW(LivoExporter{options_}, std::invalid_argument);
  for (const auto& file : files) {
    std::ifstream stream(options_.directory / file);
    EXPECT_EQ(std::string(std::istreambuf_iterator<char>(stream), {}),
              "original")
        << file;
  }
}

TEST_F(LivoExporterTest, ReportsDirectoryCreationFailure) {
  std::ofstream(options_.directory) << "blocking file";
  EXPECT_THROW(LivoExporter writer(options_), std::runtime_error);
}

TEST_F(LivoExporterTest, ReportsImageWriteFailureAndRejectsLaterWrites) {
  options_.images = true;
  LivoExporter writer(options_);
  fs::remove_all(options_.directory / "image");
  auto result = Result(UpdateKind::kVisual);
  result.color_image = cv::Mat(2, 3, CV_8UC3, cv::Scalar(1, 2, 3));
  EXPECT_THROW(writer.Write(result, Colors()), std::runtime_error);
  EXPECT_THROW(writer.Write(result, Colors()), std::logic_error);
  EXPECT_THROW(writer.Finish(), std::runtime_error);
}

TEST_F(LivoExporterTest, ColmapRestartClearsOnlyGeneratedReconstruction) {
  options_.pcd = true;
  options_.colmap = true;
  options_.mode = FrontendMode::kLidarInertialVisual;
  auto result = Result(UpdateKind::kVisual);
  {
    LivoExporter writer(options_);
    writer.Write(result, Colors());
    result.timestamp = 100.5;
    writer.Write(result, Colors());
    writer.Finish();
  }
  ASSERT_TRUE(fs::exists(options_.directory / "Colmap/images/00002.png"));
  std::ofstream(options_.directory / "keep.txt") << "keep this file";
  {
    LivoExporter writer(options_);
    writer.Write(result, Colors());
    writer.Finish();
  }
  EXPECT_TRUE(fs::exists(options_.directory / "Colmap/images/00001.png"));
  EXPECT_FALSE(fs::exists(options_.directory / "Colmap/images/00002.png"));
  EXPECT_TRUE(fs::exists(options_.directory / "keep.txt"));
}

void ExpectFileFailure(const std::function<void()>& operation,
                       const fs::path& path) {
  try {
    operation();
    FAIL() << "Expected a file error for " << path;
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string(error.what()).find(path.string()), std::string::npos)
        << error.what();
  }
}

TEST_F(LivoExporterTest, ReportsSpecificFileOnActualTextWriteFailure) {
#ifdef __linux__
  fs::create_directories(options_.directory);
  const auto path = options_.directory / "mat_out.txt";
  fs::create_symlink("/dev/full", path);
  LivoExporter writer(options_);
  ExpectFileFailure([&] { writer.Write(Result(), Colors()); }, path);
  EXPECT_THROW(writer.Write(Result(), Colors()), std::logic_error);
  EXPECT_THROW(writer.Finish(), std::runtime_error);
#else
  GTEST_SKIP() << "Requires the Linux /dev/full device";
#endif
}

TEST_F(LivoExporterTest, ReportsSpecificFileOnActualTextCloseFailure) {
#ifdef __linux__
  LivoExporter writer(options_);
  const auto path = options_.directory / "mat_out.txt";
  int descriptor = -1;
  for (const auto& entry : fs::directory_iterator("/proc/self/fd")) {
    std::error_code error;
    if (fs::read_symlink(entry.path(), error) == path && !error) {
      descriptor = std::stoi(entry.path().filename().string());
      break;
    }
  }
  ASSERT_GT(descriptor, 2);
  ASSERT_EQ(close(descriptor), 0);
  ExpectFileFailure([&] { writer.Finish(); }, path);
  EXPECT_THROW(writer.Finish(), std::runtime_error);
#else
  GTEST_SKIP() << "Requires Linux file descriptor inspection";
#endif
}

TEST_F(LivoExporterTest, InterleavedWritersKeepSeparatePcdAndImageCadences) {
  auto first_options = options_;
  first_options.directory = root_ / "first";
  first_options.mode = FrontendMode::kLidarInertialVisual;
  first_options.pcd = true;
  first_options.images = true;
  first_options.pcd_interval = 2;
  first_options.image_interval = 2;
  auto second_options = first_options;
  second_options.directory = root_ / "second";
  second_options.pcd_interval = 3;
  second_options.image_interval = 3;
  LivoExporter first(first_options);
  LivoExporter second(second_options);
  auto lidar_output = Colors();
  lidar_output.reset(new ColoredCloud);
  for (int frame = 1; frame <= 3; ++frame) {
    auto lidar = Result(UpdateKind::kLidarInertial);
    lidar.timestamp = 100 + frame * 0.25;
    auto visual = Result(UpdateKind::kVisual);
    visual.timestamp = lidar.timestamp + 0.0625;
    visual.color_image = cv::Mat(2, 3, CV_8UC3, cv::Scalar(7, 8, 9));
    first.Write(lidar, lidar_output);
    second.Write(lidar, lidar_output);
    first.Write(visual, Colors());
    second.Write(visual, Colors());
  }
  first.Finish();
  second.Finish();
  EXPECT_TRUE(fs::exists(first_options.directory / "pcd/100.500000.pcd"));
  EXPECT_TRUE(fs::exists(first_options.directory / "image/100.562500.png"));
  EXPECT_TRUE(fs::exists(second_options.directory / "pcd/100.750000.pcd"));
  EXPECT_TRUE(fs::exists(second_options.directory / "image/100.812500.png"));
  for (const auto& directory :
       {first_options.directory, second_options.directory}) {
    int clouds = 0;
    int images = 0;
    for (const auto& entry : fs::directory_iterator(directory / "pcd")) {
      if (entry.path().extension() == ".pcd") ++clouds;
    }
    for (const auto& entry : fs::directory_iterator(directory / "image")) {
      if (entry.path().extension() == ".png") ++images;
    }
    EXPECT_EQ(clouds, 1);
    EXPECT_EQ(images, 1);
  }
}

}  // namespace
}  // namespace livo_atlas
