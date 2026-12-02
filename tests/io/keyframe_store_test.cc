#include "livo_atlas/io/keyframe_store.h"

#include <gtest/gtest.h>

#if defined(__unix__)
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "mapping/keyframe_fixtures.h"

namespace livo_atlas {
namespace {
namespace fs = std::filesystem;

std::string Contents(const fs::path& path) {
  std::ifstream file(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), {}};
}
void ReplaceValue(const fs::path& path, const std::string& key,
                  const std::string& value) {
  std::istringstream input(Contents(path));
  std::string line, output;
  bool found = false;
  while (std::getline(input, line)) {
    if (line.find(key + ":") == 0) {
      line = key + ": " + value;
      found = true;
    }
    output += line + "\n";
  }
  ASSERT_TRUE(found) << path;
  std::ofstream(path) << output;
}

template <typename Operation>
void ExpectInputErrorAt(const fs::path& path, Operation operation) {
  try {
    operation();
    ADD_FAILURE() << "Expected invalid input at " << path;
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string(error.what()).find(path.string()), std::string::npos)
        << error.what();
  }
}

class KeyframeStoreTest : public testing::Test {
 protected:
  void SetUp() override {
    root_ = fs::temp_directory_path() /
            ("p5-keyframes-" +
             std::to_string(
                 std::chrono::steady_clock::now().time_since_epoch().count()));
    ASSERT_TRUE(fs::create_directories(root_));
    directory_ = root_ / "dataset";
    calibration_.camera = {"Pinhole",
                           12,
                           8,
                           .5,
                           4.1234567890123456,
                           5.5,
                           6,
                           4,
                           {.1, -.2, .001, -.002}};
    calibration_.imu_from_lidar.translation << .1, .2, .3;
  }
  void TearDown() override { fs::remove_all(root_); }
  Keyframe Frame(std::uint64_t id, bool visual = true) {
    return CaptureKeyframe(
        id, test_data::KeyframeResult(visual ? UpdateKind::kVisual
                                             : UpdateKind::kLidarOnly));
  }
  std::vector<KeyframePose> Poses(std::size_t count, double x = 10) {
    std::vector<KeyframePose> poses;
    for (std::size_t i = 0; i < count; ++i) {
      RigidTransform pose;
      pose.translation << x, 0, 0;
      poses.push_back({i, pose});
    }
    return poses;
  }
  fs::path root_, directory_;
  Calibration calibration_;
};

TEST_F(KeyframeStoreTest,
       ReopensImagesCloudsCalibrationAndExactDoubleMetadata) {
  auto frame = Frame(0);
  frame.timestamp = 1000000000.1234567;
  frame.cloud_timestamp = 1000000000.1234565;
  frame.image_timestamp = 1000000000.1234566;
  {
    KeyframeStore writer(directory_, calibration_);
    writer.Append(frame);
    writer.Append(Frame(1, false));
  }
  KeyframeStore reader(directory_);
  EXPECT_EQ(reader.ids(), (std::vector<std::uint64_t>{0, 1}));
  const auto loaded = reader.Read(0);
  EXPECT_EQ(loaded.timestamp, 1000000000.1234567);
  EXPECT_EQ(loaded.cloud_timestamp, 1000000000.1234565);
  EXPECT_EQ(loaded.image_timestamp, 1000000000.1234566);
  EXPECT_EQ(loaded.inverse_exposure_time, .8);
  EXPECT_EQ(loaded.odom_from_body.rotation, frame.odom_from_body.rotation);
  EXPECT_EQ(loaded.camera_from_odom->translation, Eigen::Vector3d(7, 8, 9));
  EXPECT_EQ(reader.calibration().camera.width, 12);
  EXPECT_EQ(reader.calibration().camera.scale, .5);
  EXPECT_EQ(reader.calibration().camera.fx, 4.1234567890123456);
  EXPECT_EQ(reader.calibration().camera.distortion,
            (std::array<double, 4>{.1, -.2, .001, -.002}));
  EXPECT_EQ(reader.calibration().imu_from_lidar.translation,
            Eigen::Vector3d(.1, .2, .3));
  ASSERT_EQ(loaded.image.rows, 4);
  ASSERT_EQ(loaded.image.cols, 6);
  EXPECT_EQ(loaded.image.at<cv::Vec3b>(3, 5), cv::Vec3b(7, 8, 9));
  ASSERT_EQ(loaded.cloud->size(), 1u);
  EXPECT_FLOAT_EQ(loaded.cloud->front().x, 1);
  EXPECT_FLOAT_EQ(loaded.cloud->front().intensity, 42);
  const auto plain = reader.Read(1);
  EXPECT_FALSE(plain.image_timestamp);
  EXPECT_TRUE(plain.image.empty());
  EXPECT_FALSE(fs::exists(directory_ / "frames/1/image.png"));
}

TEST_F(KeyframeStoreTest, ReadBodyCloudDoesNotDecodeImages) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0));
  KeyframeStore reader(directory_);
  const auto original = reader.Read(0).cloud;
  fs::remove(directory_ / "frames/0/image.png");
  const auto cloud = reader.ReadBodyCloud(0, 1);
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_FLOAT_EQ(cloud->front().x, original->front().x);
  EXPECT_FLOAT_EQ(cloud->front().intensity, original->front().intensity);
  EXPECT_THROW(reader.Read(0), std::runtime_error);
  EXPECT_THROW(reader.ReadBodyCloud(1, 1), std::out_of_range);
  EXPECT_THROW(reader.ReadBodyCloud(0, 0), std::invalid_argument);
}

TEST_F(KeyframeStoreTest, ReadBodyCloudChecksLimitBeforePayloadAllocation) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  KeyframeStore reader(directory_);
  EXPECT_EQ(reader.ReadBodyCloud(0, 1)->size(), 1u);
  const auto metadata = directory_ / "frames/0/frame.yml";
  ReplaceValue(metadata, "cloud_points", "\"1000000000\"");
  EXPECT_THROW(reader.ReadBodyCloud(0, 1), std::runtime_error);
}

TEST_F(KeyframeStoreTest, ReadBodyCloudRejectsOversizedPointLayout) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  const auto path = directory_ / "frames/0/cloud.pcd";
  {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output << "VERSION .7\nFIELDS x y z intensity padding\n"
              "SIZE 4 4 4 4 1\nTYPE F F F F U\n"
              "COUNT 1 1 1 1 1048576\nWIDTH 1\nHEIGHT 1\n"
              "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA binary\n";
    output.seekp(16 + 1048576 - 1, std::ios::cur);
    output.put('\0');
  }
  KeyframeStore reader(directory_);
  EXPECT_THROW(reader.ReadBodyCloud(0, 1), std::runtime_error);
}

TEST_F(KeyframeStoreTest, ReadBodyCloudRejectsNonfiniteAndTruncatedPayload) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  const auto path = directory_ / "frames/0/cloud.pcd";
  const auto original = Contents(path);
  auto corrupted = original;
  const std::string marker = "DATA binary\n";
  const auto pos = corrupted.find(marker);
  ASSERT_NE(pos, std::string::npos);
  const auto offset = pos + marker.size();
  ASSERT_GE(corrupted.size(), offset + sizeof(float));
  const float infinite = std::numeric_limits<float>::infinity();
  std::memcpy(&corrupted[offset], &infinite, sizeof(infinite));
  std::ofstream(path, std::ios::binary | std::ios::trunc)
      .write(corrupted.data(), corrupted.size());
  KeyframeStore reader(directory_);
  EXPECT_THROW(reader.ReadBodyCloud(0, 1), std::runtime_error);
  std::ofstream(path, std::ios::binary | std::ios::trunc)
      .write(original.data(), original.size());
  fs::resize_file(path, original.size() - 1);
  EXPECT_THROW(reader.ReadBodyCloud(0, 1), std::runtime_error);
}

TEST_F(KeyframeStoreTest, RejectsPngCloseFailureWithoutCommittingTheFrame) {
#if defined(__unix__)
  calibration_.camera = {"Pinhole", 24, 24, 1, 12, 12, 11.5, 11.5, {}};
  auto frame = Frame(1);
  frame.image = cv::Mat(24, 24, CV_8UC3);
  cv::RNG random(123);
  random.fill(frame.image, cv::RNG::UNIFORM, 0, 256);
  const auto control = root_ / "unrestricted";
  {
    KeyframeStore writer(control, calibration_);
    writer.Append(Frame(0, false));
    writer.Append(frame);
  }
  ASSERT_GT(fs::file_size(control / "frames/1/image.png"), 1500u);
  ASSERT_LT(fs::file_size(control / "frames/1/frame.yml"), 1500u);
  ASSERT_LT(fs::file_size(control / "frames/1/cloud.pcd"), 1500u);
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  const auto original = Contents(directory_ / "frames/0/frame.yml");
  cv::setNumThreads(1);
  const auto child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    std::signal(SIGXFSZ, SIG_IGN);
    const rlimit limit{1500, 1500};
    if (setrlimit(RLIMIT_FSIZE, &limit) != 0) _exit(3);
    try {
      writer.Append(frame);
    } catch (const std::runtime_error& error) {
      const auto path = directory_ / "frames/.pending-1/image.png";
      if (std::string(error.what()).find(path.string()) == std::string::npos)
        _exit(4);
      try {
        writer.Append(frame);
        _exit(5);
      } catch (const std::logic_error&) {
      }
      try {
        writer.WritePoses(1, Poses(1));
        _exit(6);
      } catch (const std::logic_error&) {
      }
      _exit(0);
    }
    _exit(2);
  }
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_FALSE(fs::exists(directory_ / "frames/1"));
  EXPECT_EQ(Contents(directory_ / "frames/0/frame.yml"), original);
  KeyframeStore reader(directory_);
  EXPECT_EQ(reader.ids(), (std::vector<std::uint64_t>{0}));
  EXPECT_EQ(reader.Read(0).id, 0u);
#else
  GTEST_SKIP() << "RLIMIT_FSIZE fault injection requires Unix";
#endif
}

TEST_F(KeyframeStoreTest,
       OptimizedVersionsRebuildCloudsWithoutOverwritingRawData) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  const auto original = Contents(directory_ / "frames/0/frame.yml");
  writer.WritePoses(1, Poses(1));
  constexpr std::uint64_t kLargeVersion = 4294967297ULL;
  writer.WritePoses(kLargeVersion, Poses(1, 20));
  KeyframeStore reader(directory_);
  const auto frame = reader.Read(0);
  const auto poses = reader.ReadPoses(1);
  ASSERT_EQ(poses.size(), 1u);
  EXPECT_EQ(poses[0].id, 0u);
  const auto rebuilt =
      TransformKeyframeCloud(frame, poses[0].parent_from_body());
  EXPECT_FLOAT_EQ(rebuilt[0].x, 11);
  EXPECT_FLOAT_EQ(rebuilt[0].y, 0);
  EXPECT_FLOAT_EQ(rebuilt[0].z, 0);
  EXPECT_EQ(
      reader.ReadPoses(kLargeVersion)[0].parent_from_body().translation.x(),
      20);
  EXPECT_EQ(Contents(directory_ / "frames/0/frame.yml"), original);
  EXPECT_EQ(frame.odom_from_body.translation, Eigen::Vector3d(1, 2, 3));
  EXPECT_FLOAT_EQ(frame.cloud->front().x, 1);
}

TEST_F(KeyframeStoreTest, PoseVersionsKeepTheirCommittedFrameFrontier) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  writer.WritePoses(1, Poses(1));
  writer.Append(Frame(1, false));
  writer.WritePoses(2, Poses(2));
  KeyframeStore reader(directory_);
  EXPECT_EQ(reader.ids().size(), 2u);
  EXPECT_EQ(reader.ReadPoses(1).size(), 1u);
  EXPECT_EQ(reader.ReadPoses(2).size(), 2u);
}

TEST_F(KeyframeStoreTest,
       ExistingDirectoryAndInvalidCalibrationHaveNoSideEffects) {
  fs::create_directory(directory_);
  std::ofstream(directory_ / "keep.txt") << "original";
  EXPECT_THROW(KeyframeStore(directory_, calibration_), std::exception);
  EXPECT_EQ(Contents(directory_ / "keep.txt"), "original");
  calibration_.camera.fx = 0;
  const auto fresh = root_ / "invalid";
  EXPECT_THROW(KeyframeStore(fresh, calibration_), std::invalid_argument);
  EXPECT_FALSE(fs::exists(fresh));
}

TEST_F(KeyframeStoreTest, InputErrorsIdentifyTargetsBeforeCreatingOutput) {
  auto invalid = calibration_;
  invalid.camera.fx = 0;
  ExpectInputErrorAt(directory_,
                     [&] { KeyframeStore store(directory_, invalid); });
  EXPECT_FALSE(fs::exists(directory_));
  KeyframeStore writer(directory_, calibration_);
  auto frame = Frame(0);
  frame.image = cv::Mat(4, 5, CV_8UC3);
  const auto path = directory_ / "frames/0";
  ExpectInputErrorAt(path, [&] { writer.Append(frame); });
  frame = Frame(0);
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  cloud->front().intensity = std::numeric_limits<float>::quiet_NaN();
  frame.cloud = cloud;
  ExpectInputErrorAt(path, [&] { writer.Append(frame); });
  EXPECT_TRUE(writer.ids().empty());
  EXPECT_TRUE(fs::is_empty(directory_ / "frames"));
  writer.Append(Frame(0));
  EXPECT_EQ(writer.Read(0).id, 0u);
}

TEST_F(KeyframeStoreTest, PoseInputErrorsIdentifyVersionsWithoutWriting) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  writer.Append(Frame(1, false));
  auto poses = Poses(2);
  poses[1].id = 0;
  ExpectInputErrorAt(directory_ / "poses/3.yml",
                     [&] { writer.WritePoses(3, poses); });
  ExpectInputErrorAt(directory_ / "poses/0.yml",
                     [&] { writer.WritePoses(0, Poses(2)); });
  ExpectInputErrorAt(directory_ / "poses/0.yml", [&] { writer.ReadPoses(0); });
  EXPECT_TRUE(fs::is_empty(directory_ / "poses"));
  writer.WritePoses(3, Poses(2));
  EXPECT_EQ(writer.ReadPoses(3).size(), 2u);
}

TEST_F(KeyframeStoreTest, InvalidFrameDoesNotAdvanceIdsOrCreatePartialFiles) {
  KeyframeStore writer(directory_, calibration_);
  EXPECT_THROW(writer.Append(Frame(1)), std::invalid_argument);
  auto wrong = Frame(0);
  wrong.image = cv::Mat(4, 5, CV_8UC3);
  EXPECT_THROW(writer.Append(wrong), std::invalid_argument);
  EXPECT_TRUE(fs::is_empty(directory_ / "frames"));
  writer.Append(Frame(0));
  const auto original = Contents(directory_ / "frames/0/frame.yml");
  EXPECT_THROW(writer.Append(Frame(0)), std::invalid_argument);
  EXPECT_THROW(writer.Append(Frame(2)), std::invalid_argument);
  wrong = Frame(1);
  wrong.calibration_id = 1;
  EXPECT_THROW(writer.Append(wrong), std::invalid_argument);
  EXPECT_EQ(Contents(directory_ / "frames/0/frame.yml"), original);
  writer.Append(Frame(1));
  EXPECT_EQ(writer.ids().size(), 2u);
}

TEST_F(KeyframeStoreTest, RejectsInconsistentCloudShapeBeforeWriting) {
  KeyframeStore writer(directory_, calibration_);
  auto frame = Frame(0, false);
  PointCloud::Ptr cloud(new PointCloud(*frame.cloud));
  frame.cloud = cloud;
  for (const auto& shape : {std::pair<std::uint32_t, std::uint32_t>{0, 0},
                            {2, 1},
                            {1, 0},
                            {4294967295U, 4294967295U}}) {
    cloud->width = shape.first;
    cloud->height = shape.second;
    EXPECT_THROW(ValidateKeyframe(frame), std::invalid_argument);
    ASSERT_THROW(writer.Append(frame), std::invalid_argument);
    EXPECT_TRUE(writer.ids().empty());
    EXPECT_TRUE(fs::is_empty(directory_ / "frames"));
  }
  cloud->width = cloud->height = 1;
  writer.Append(frame);
  EXPECT_EQ(writer.Read(0).cloud->size(), 1u);
}

TEST_F(KeyframeStoreTest,
       PoseVersionsRequireExactlyTheCommittedIdsAndValidPoses) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  writer.Append(Frame(1, false));
  EXPECT_THROW(writer.WritePoses(0, Poses(2)), std::invalid_argument);
  EXPECT_THROW(writer.WritePoses(1, Poses(1)), std::invalid_argument);
  auto poses = Poses(2);
  poses[1].id = 0;
  EXPECT_THROW(writer.WritePoses(1, poses), std::invalid_argument);
  poses[1].id = 2;
  EXPECT_THROW(writer.WritePoses(1, poses), std::invalid_argument);
  poses = Poses(2);
  poses[1].map_from_body.rotation.setZero();
  EXPECT_THROW(writer.WritePoses(1, poses), std::invalid_argument);
  EXPECT_TRUE(fs::is_empty(directory_ / "poses"));
  writer.WritePoses(1, Poses(2));
  const auto original = Contents(directory_ / "poses/1.yml");
  EXPECT_THROW(writer.WritePoses(1, Poses(2, 99)), std::invalid_argument);
  EXPECT_EQ(Contents(directory_ / "poses/1.yml"), original);
}

TEST_F(KeyframeStoreTest,
       ReopenedStoreKeepsFramesReadOnlyAndAllowsNewPoseVersion) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0));
  KeyframeStore reader(directory_);
  EXPECT_THROW(reader.Append(Frame(1)), std::logic_error);
  reader.WritePoses(1, Poses(1));
  EXPECT_EQ(reader.ReadPoses(1).size(), 1u);
  EXPECT_THROW(reader.Read(1), std::out_of_range);
  EXPECT_THROW(reader.ReadPoses(0), std::invalid_argument);
  EXPECT_THROW(reader.ReadPoses(2), std::runtime_error);
}

TEST_F(KeyframeStoreTest, PendingDirectoriesAreIgnoredButCommittedGapsFail) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0));
  fs::create_directory(directory_ / "frames/.pending-1");
  std::ofstream(directory_ / "frames/.pending-1/image.png") << "partial";
  EXPECT_EQ(KeyframeStore(directory_).ids().size(), 1u);
  fs::rename(directory_ / "frames/.pending-1", root_ / "interrupted");
  writer.Append(Frame(1));
  fs::rename(directory_ / "frames/0", root_ / "saved-frame");
  EXPECT_THROW(KeyframeStore{directory_}, std::runtime_error);
}

TEST_F(KeyframeStoreTest, RejectsUnknownSchemaAndInvalidFloatingMetadata) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0));
  ReplaceValue(directory_ / "frames/0/frame.yml", "timestamp", "\"nan\"");
  EXPECT_THROW(writer.Read(0), std::runtime_error);
  ReplaceValue(directory_ / "dataset.yml", "schema_version", "999");
  EXPECT_THROW(KeyframeStore{directory_}, std::runtime_error);
}

TEST_F(KeyframeStoreTest, RejectsYamlIntegersBeforeOpenCvCanNarrowThem) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0));
  const auto metadata = directory_ / "dataset.yml";
  const auto original = Contents(metadata);
  for (const auto* value : {"4294967297", "-4294967295", "+4294967297",
                            "0x100000001", "040000000001"}) {
    ReplaceValue(metadata, "schema_version", value);
    EXPECT_THROW(KeyframeStore{directory_}, std::runtime_error);
    std::ofstream(metadata) << original;
  }
  const auto frame = directory_ / "frames/0/frame.yml";
  const auto original_frame = Contents(frame);
  for (const auto* value : {"4294967297", "-4294967295"}) {
    ReplaceValue(frame, "has_image", value);
    EXPECT_THROW(writer.Read(0), std::runtime_error);
    std::ofstream(frame) << original_frame;
  }
  auto alias = original;
  const auto width = alias.find("width: 12");
  ASSERT_NE(width, std::string::npos);
  alias.replace(width, std::string("width: 12").size(), "width: 4294967308");
  std::ofstream(metadata) << alias;
  EXPECT_THROW(KeyframeStore{directory_}, std::runtime_error);
  std::ofstream(metadata) << original;
  EXPECT_EQ(KeyframeStore(directory_).Read(0).id, 0u);
}

TEST_F(KeyframeStoreTest, RejectsMissingWrongTypeAndWrongSizedImageAssets) {
  KeyframeStore writer(directory_, calibration_);
  const auto frame = Frame(0);
  writer.Append(frame);
  const auto file = directory_ / "frames/0/image.png";
  fs::remove(file);
  EXPECT_THROW(writer.Read(0), std::runtime_error);
  ASSERT_TRUE(
      cv::imwrite(file.string(), cv::Mat(4, 6, CV_8UC1, cv::Scalar(1))));
  EXPECT_THROW(writer.Read(0), std::runtime_error);
  ASSERT_TRUE(
      cv::imwrite(file.string(), cv::Mat(4, 5, CV_8UC3, cv::Scalar(1))));
  EXPECT_THROW(writer.Read(0), std::runtime_error);
  ASSERT_TRUE(cv::imwrite(file.string(), frame.image));
  EXPECT_EQ(writer.Read(0).image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
}

TEST_F(KeyframeStoreTest, RejectsTruncatedMissingAndWrongFieldClouds) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  const auto path = directory_ / "frames/0/cloud.pcd";
  const auto original = Contents(path);
  fs::resize_file(path, original.size() - 1);
  EXPECT_THROW(writer.Read(0), std::runtime_error);
  fs::remove(path);
  EXPECT_THROW(writer.Read(0), std::runtime_error);
  std::ofstream file(path, std::ios::binary);
  file << "VERSION 0.7\nFIELDS x y q intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
          "COUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n";
  const std::string body(16, '\0');
  file.write(body.data(), body.size());
  file.close();
  EXPECT_THROW(writer.Read(0), std::runtime_error);
}

TEST_F(KeyframeStoreTest, OversizedCloudHeaderFailsBeforePointAllocation) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  ReplaceValue(directory_ / "frames/0/frame.yml", "cloud_points",
               "\"1000000000\"");
  std::ofstream file(directory_ / "frames/0/cloud.pcd", std::ios::binary);
  file << "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
          "COUNT 1 1 1 1\nWIDTH 1000000000\nHEIGHT 1\nPOINTS 1000000000\nDATA "
          "binary\n";
  file.close();
  EXPECT_THROW(writer.Read(0), std::runtime_error);
}

#if defined(__unix__) && GTEST_HAS_DEATH_TEST
TEST_F(KeyframeStoreTest, RejectsAmbiguousPcdHeadersWithBoundedMemory) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0, false));
  const auto path = directory_ / "frames/0/cloud.pcd";
  const auto original = Contents(path);
  for (const std::string key :
       {"POINTS", "POINTS_suffix", "WIDTH", "HEIGHT", "COLUMNS"}) {
    const auto marker = key == "POINTS_suffix" ? "POINTS"
                        : key == "COLUMNS"     ? "FIELDS"
                                               : key;
    auto contents = original;
    contents.insert(contents.find(marker), key + " 1000000000\n");
    std::ofstream(path, std::ios::binary) << contents;
    // A tiny file must fail in our header check, rather than reach PCL's
    // allocation at every POINTS prefix. The child cannot allocate 32 GB.
    EXPECT_EXIT(
        {
          rlimit limit{};
          if (getrlimit(RLIMIT_AS, &limit)) std::_Exit(2);
          limit.rlim_cur =
              std::min(limit.rlim_cur, rlim_t{4} * 1024 * 1024 * 1024);
          if (setrlimit(RLIMIT_AS, &limit)) std::_Exit(2);
          try {
            writer.Read(0);
          } catch (const std::exception& error) {
            LOG(ERROR) << error.what();
            std::_Exit(0);
          }
          std::_Exit(1);
        },
        testing::ExitedWithCode(0), "PCD header (field|keyword)");
  }
  std::ofstream(path, std::ios::binary) << original;
  EXPECT_EQ(writer.Read(0).cloud->size(), 1u);
}
#endif

TEST_F(KeyframeStoreTest,
       WriteFailurePreservesCommittedFramesAndLatchesWriter) {
  KeyframeStore writer(directory_, calibration_);
  writer.Append(Frame(0));
  const auto original = Contents(directory_ / "frames/0/frame.yml");
  fs::rename(directory_ / "frames", root_ / "saved-frames");
  std::ofstream(directory_ / "frames") << "blocking file";
  EXPECT_THROW(writer.Append(Frame(1)), std::runtime_error);
  fs::remove(directory_ / "frames");
  fs::rename(root_ / "saved-frames", directory_ / "frames");
  EXPECT_THROW(writer.Append(Frame(1)), std::logic_error);
  EXPECT_EQ(Contents(directory_ / "frames/0/frame.yml"), original);
  KeyframeStore reader(directory_);
  EXPECT_EQ(reader.ids().size(), 1u);
  EXPECT_EQ(reader.Read(0).image.at<cv::Vec3b>(0, 0), cv::Vec3b(7, 8, 9));
}
TEST_F(KeyframeStoreTest, ReadsTimestampWithoutOpeningSensorAssets) {
  KeyframeStore writer(directory_, calibration_);
  auto frame = Frame(0);
  frame.timestamp = 1234567890.125;
  writer.Append(frame);
  fs::remove(directory_ / "frames/0/image.png");
  fs::remove(directory_ / "frames/0/cloud.pcd");
  EXPECT_DOUBLE_EQ(writer.ReadTimestamp(0), 1234567890.125);
  ReplaceValue(directory_ / "frames/0/frame.yml", "timestamp", "\"nan\"");
  EXPECT_THROW(writer.ReadTimestamp(0), std::runtime_error);
  ReplaceValue(directory_ / "frames/0/frame.yml", "timestamp", "\"1\"");
  ReplaceValue(directory_ / "frames/0/frame.yml", "id", "\"1\"");
  EXPECT_THROW(writer.ReadTimestamp(0), std::runtime_error);
}

}  // namespace
}  // namespace livo_atlas
