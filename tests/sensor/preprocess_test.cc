#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iterator>
#include <new>
#include <utility>
#include <vector>

#include "livo_atlas/sensor/lidar_preprocessor.h"
#include "livo_atlas/sensor/lidar_scan.h"

namespace livo_atlas {
namespace {

class SensorPreprocessTest : public ::testing::Test {
 protected:
  void SetUp() override {
    preprocess_.feature_enabled = false;
    preprocess_.blind_sqr = 1;
    preprocess_.point_filter_num = 1;
  }

  LidarPreprocessor preprocess_;
};

TEST_F(SensorPreprocessTest,
       LivoxKeepsFilteringTimingRepairAndOutputOwnership) {
  std::vector<LivoxPoint> points(4);
  for (auto& point : points) {
    point.x = 2;
    point.reflectivity = 17;
  }
  points[1].offset_time = 4167;
  points[2].offset_time = 2000000;
  points[3].line = 6;  // Excluded by the original six-line configuration.
  PointCloud first;
  preprocess_.Process(LidarScan{17, points}, &first);
  ASSERT_EQ(first.size(), 3);
  EXPECT_FLOAT_EQ(first[0].curvature, 0);
  EXPECT_FLOAT_EQ(first[1].curvature, 0.004167f);
  EXPECT_FLOAT_EQ(first[2].curvature, 0.008333667f);
  EXPECT_FLOAT_EQ(first[1].intensity, 17);
  preprocess_.point_filter_num = 2;
  PointCloud second;
  preprocess_.Process(LidarScan{18, points}, &second);
  ASSERT_EQ(second.size(), 1);
  EXPECT_FLOAT_EQ(second[0].curvature, 0.004167f);
  EXPECT_EQ(first.size(), 3);
}

TEST_F(SensorPreprocessTest, InvalidLivoxLinesDoNotBreakValidPointTiming) {
  std::vector<LivoxPoint> points(5);
  for (auto& point : points) point.x = 2;
  points[1].offset_time = 500000;
  points[2].line = preprocess_.N_SCANS;
  points[2].offset_time = 750000;
  points[3].offset_time = 1000000;
  points[4].offset_time = 1500000;
  for (int filter : {1, 2}) {
    for (bool blind_point : {false, true}) {
      preprocess_.point_filter_num = filter;
      points[1].x = blind_point ? 0.1 : 2;
      for (int repeat = 0; repeat < 2; ++repeat) {
        PointCloud result;
        preprocess_.Process(LidarScan{100.0 + repeat, points}, &result);
        if (filter == 1) {
          ASSERT_EQ(result.size(), blind_point ? 3u : 4u);
          EXPECT_FLOAT_EQ(PointTimeOffsetMs(result[result.size() - 2]), 1);
        } else {
          ASSERT_EQ(result.size(), blind_point ? 1u : 2u);
        }
        EXPECT_FLOAT_EQ(PointTimeOffsetMs(result.back()), 1.5);
      }
    }
  }
}

TEST_F(SensorPreprocessTest, InvalidFirstLivoxPointDoesNotSetTimeOrigin) {
  std::vector<LivoxPoint> points(3);
  for (auto& point : points) point.x = 2;
  points[0].line = preprocess_.N_SCANS;
  points[1].offset_time = 2000000;
  points[2].offset_time = 500000;
  PointCloud result;
  preprocess_.Process(LidarScan{100, points}, &result);
  ASSERT_EQ(result.size(), 2u);
  EXPECT_FLOAT_EQ(PointTimeOffsetMs(result[0]), 0);
  EXPECT_FLOAT_EQ(PointTimeOffsetMs(result[1]), 0.5);
}

TEST(SensorPreprocessDefaultsTest, FeatureThresholdsIgnorePreviousStorage) {
  alignas(LidarPreprocessor) std::byte storage[sizeof(LidarPreprocessor)];
  std::fill(std::begin(storage), std::end(storage), std::byte{0x7f});
  auto* preprocess = new (storage) LidarPreprocessor;
  preprocess->Configure(true, kLivox, 1, 1);
  std::vector<LivoxPoint> points(64);
  for (int i = 0; i < 64; ++i) {
    points[i].x = 5;
    points[i].y = i * 0.01;
    points[i].tag = 0x10;
    points[i].offset_time = i * 4000;
  }
  PointCloud result;
  preprocess->Process(LidarScan{100, points}, &result);
  EXPECT_FALSE(result.empty());
  for (const auto& point : result) {
    EXPECT_TRUE(std::isfinite(point.x));
    EXPECT_TRUE(std::isfinite(PointTimeOffsetMs(point)));
  }
  preprocess->~LidarPreprocessor();
}

template <typename Point>
pcl::PointCloud<Point> UnorderedCloud() {
  pcl::PointCloud<Point> points(3, 1);
  for (int i = 0; i < 3; ++i) {
    points[i] = Point{};
    points[i].x = i + 2;
  }
  return points;
}

TEST_F(SensorPreprocessTest, OrdersTimesStablyForEveryLayout) {
  std::vector<LivoxPoint> livox(3);
  for (int i = 0; i < 3; ++i) livox[i].x = i + 2;
  livox[0].offset_time = livox[2].offset_time = 500000;
  auto ouster = UnorderedCloud<OusterPoint>();
  ouster[0].t = ouster[2].t = 500000;
  auto velodyne = UnorderedCloud<VelodynePoint>();
  velodyne[0].time = velodyne[2].time = 500;
  auto xt32 = UnorderedCloud<Xt32Point>();
  auto pandar = UnorderedCloud<Pandar128Point>();
  auto robosense = UnorderedCloud<RobosensePoint>();
  for (int i = 0; i < 3; ++i) {
    const double time = i == 1 ? 100 : 100.0005;
    xt32[i].timestamp = pandar[i].timestamp = robosense[i].timestamp = time;
  }
  for (const LidarPoints& points : std::vector<LidarPoints>{
           livox, ouster, velodyne, xt32, pandar, robosense}) {
    PointCloud result;
    preprocess_.Process(LidarScan{100, points}, &result);
    ASSERT_EQ(result.size(), 3u);
    EXPECT_FLOAT_EQ(result[0].x, 3);
    EXPECT_FLOAT_EQ(result[1].x, 2);
    EXPECT_FLOAT_EQ(result[2].x, 4);
    EXPECT_LE(PointTimeOffsetMs(result[0]), PointTimeOffsetMs(result[1]));
    EXPECT_FLOAT_EQ(PointTimeOffsetMs(result[1]), PointTimeOffsetMs(result[2]));
  }
  const auto depth = UnorderedCloud<pcl::PointXYZRGB>();
  PointCloud result;
  preprocess_.Process(LidarScan{100, depth}, &result);
  ASSERT_EQ(result.size(), 3u);
  for (int i = 0; i < 3; ++i) EXPECT_FLOAT_EQ(result[i].x, i + 2);
}

TEST_F(SensorPreprocessTest, OusterConvertsNanosecondsAndSorts) {
  pcl::PointCloud<OusterPoint> points;
  OusterPoint point{};
  point.x = 2;
  point.t = 2500000;
  points.push_back(point);
  point.t = 1000000;
  points.push_back(point);
  PointCloud result;
  preprocess_.Process(LidarScan{17, points}, &result);
  ASSERT_EQ(result.size(), 2);
  EXPECT_FLOAT_EQ(result[0].curvature, 1);
  EXPECT_FLOAT_EQ(result[1].curvature, 2.5);
}

TEST_F(SensorPreprocessTest, VelodyneRetainsOriginalTimeDivision) {
  pcl::PointCloud<VelodynePoint> points;
  VelodynePoint point{};
  point.x = 2;
  point.time = 2500;
  points.push_back(point);
  PointCloud result;
  preprocess_.Process(LidarScan{17, points}, &result);
  ASSERT_EQ(result.size(), 1);
  EXPECT_FLOAT_EQ(result[0].curvature, 2.5);
}

TEST_F(SensorPreprocessTest, VelodyneRepairsMissingTimesAcrossYawWrap) {
  pcl::PointCloud<VelodynePoint> scan;
  VelodynePoint point{};
  point.x = 2;
  scan.push_back(point);
  point.x = 0;
  point.y = -2;
  scan.push_back(point);
  point.y = 2;
  scan.push_back(point);
  point.y = -2;
  scan.push_back(point);

  PointCloud result;
  preprocess_.Process(LidarScan{17, scan}, &result);
  ASSERT_EQ(result.size(), 3u);
  const double quarter_turn_deg = std::atan2(2.0f, 0.0f) * 57.2957;
  const float first_offset_ms = quarter_turn_deg / 3.61;
  const float second_offset_ms = (360.0 - quarter_turn_deg) / 3.61;
  const float wrapped_offset_ms = first_offset_ms + 360.0 / 3.61;
  EXPECT_EQ(result[0].curvature, first_offset_ms);
  EXPECT_EQ(result[1].curvature, second_offset_ms);
  EXPECT_EQ(result[2].curvature, wrapped_offset_ms);
}

template <typename Point>
PointCloud ProcessTimestampCloud(LidarPreprocessor* preprocess) {
  pcl::PointCloud<Point> points;
  Point point{};
  point.x = 2;
  point.timestamp = 1000;
  point.intensity = 255;
  points.push_back(point);
  point.timestamp = 1000.0025;
  points.push_back(point);
  PointCloud result;
  preprocess->Process(LidarScan{17, points}, &result);
  return result;
}

TEST_F(SensorPreprocessTest, Xt32UsesDifferenceFromFirstPoint) {
  const auto result = ProcessTimestampCloud<Xt32Point>(&preprocess_);
  ASSERT_EQ(result.size(), 2);
  EXPECT_FLOAT_EQ(result[0].curvature, 0);
  EXPECT_FLOAT_EQ(result[1].curvature, 2.5);
  EXPECT_FLOAT_EQ(result[1].intensity, 255);
}

TEST_F(SensorPreprocessTest, Pandar128NormalizesByteIntensity) {
  const auto result = ProcessTimestampCloud<Pandar128Point>(&preprocess_);
  ASSERT_EQ(result.size(), 2);
  EXPECT_FLOAT_EQ(result[1].curvature, 2.5);
  EXPECT_FLOAT_EQ(result[1].intensity, 1);
}

TEST_F(SensorPreprocessTest, RobosenseRetainsFloatIntensity) {
  const auto result = ProcessTimestampCloud<RobosensePoint>(&preprocess_);
  ASSERT_EQ(result.size(), 2);
  EXPECT_FLOAT_EQ(result[1].curvature, 2.5);
  EXPECT_FLOAT_EQ(result[1].intensity, 255);
}

TEST_F(SensorPreprocessTest, DepthCloudKeepsRgbAndHasZeroOffsets) {
  pcl::PointCloud<pcl::PointXYZRGB> points;
  pcl::PointXYZRGB point;
  point.x = 2;
  point.r = 1;
  point.g = 2;
  point.b = 3;
  points.push_back(point);
  PointCloud result;
  preprocess_.Process(LidarScan{17, points}, &result);
  ASSERT_EQ(result.size(), 1);
  EXPECT_FLOAT_EQ(result[0].normal_x, 1);
  EXPECT_FLOAT_EQ(result[0].normal_y, 2);
  EXPECT_FLOAT_EQ(result[0].normal_z, 3);
  EXPECT_FLOAT_EQ(result[0].curvature, 0);
}

TEST_F(SensorPreprocessTest, EmptyInputClearsPreviousOutputForEveryLayout) {
  std::vector<LidarPoints> layouts = {
      std::vector<LivoxPoint>{},        pcl::PointCloud<VelodynePoint>{},
      pcl::PointCloud<OusterPoint>{},   pcl::PointCloud<pcl::PointXYZRGB>{},
      pcl::PointCloud<Xt32Point>{},     pcl::PointCloud<Pandar128Point>{},
      pcl::PointCloud<RobosensePoint>{}};
  for (auto& points : layouts) {
    PointCloud result;
    result.resize(1);
    preprocess_.Process(LidarScan{17, std::move(points)}, &result);
    EXPECT_TRUE(result.empty());
  }
}

TEST(SensorPreprocessDefaultsTest, BlindRadiusIgnoresPreviousStorageBytes) {
  alignas(LidarPreprocessor) std::byte storage[sizeof(LidarPreprocessor)];
  std::fill(std::begin(storage), std::end(storage), std::byte{0x7f});
  auto* preprocess = new (storage) LidarPreprocessor;
  EXPECT_DOUBLE_EQ(preprocess->blind_sqr, 0.0001);
  preprocess->~LidarPreprocessor();
}

TEST_F(SensorPreprocessTest, SetUpdatesBlindRadiusUsedForFiltering) {
  preprocess_.Configure(false, kOuster, 3, 1);
  pcl::PointCloud<OusterPoint> points;
  OusterPoint point{};
  point.x = 2;
  points.push_back(point);
  point.x = 4;
  points.push_back(point);
  PointCloud result;
  preprocess_.Process(LidarScan{17, points}, &result);
  ASSERT_EQ(result.size(), 1);
  EXPECT_FLOAT_EQ(result[0].x, 4);
}

TEST_F(SensorPreprocessTest, InvalidRingsCannotIndexYawFallbackArrays) {
  for (bool feature_enabled : {false, true}) {
    EXPECT_EXIT(
        {
          preprocess_.feature_enabled = feature_enabled;
          preprocess_.N_SCANS = 128;
          pcl::PointCloud<VelodynePoint> points;
          VelodynePoint point{};
          point.x = 2;
          point.ring = feature_enabled ? 80 : 65535;
          points.push_back(point);
          point.ring = 0;
          points.push_back(point);
          point.y = -1;
          points.push_back(point);
          PointCloud result;
          preprocess_.Process(LidarScan{17, points}, &result);
          const bool valid = feature_enabled ? preprocess_.pl_buff[80].empty()
                                             : result.size() == 1;
          std::_Exit(valid ? 0 : 1);
        },
        ::testing::ExitedWithCode(0), "");
  }
  // XT32 uses the same fixed-size yaw fallback when timestamp is absent.
  EXPECT_EXIT(
      {
        preprocess_.feature_enabled = true;
        preprocess_.N_SCANS = 128;
        pcl::PointCloud<Xt32Point> points;
        Xt32Point point{};
        point.x = 2;
        point.ring = 80;
        points.push_back(point);
        PointCloud result;
        preprocess_.Process(LidarScan{17, points}, &result);
        std::_Exit(preprocess_.pl_buff[80].empty() ? 0 : 1);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST_F(SensorPreprocessTest, SparseOusterFeatureLinesReturnSafely) {
  EXPECT_EXIT(
      {
        preprocess_.feature_enabled = true;
        pcl::PointCloud<OusterPoint> points;
        OusterPoint point{};
        point.x = 2;
        points.push_back(point);
        PointCloud result;
        preprocess_.Process(LidarScan{17, points}, &result);
        std::_Exit(result.empty() ? 0 : 1);
      },
      ::testing::ExitedWithCode(0), "");
}

TEST_F(SensorPreprocessTest, AllBlindFeatureLineReturnsSafely) {
  EXPECT_EXIT(
      {
        preprocess_.feature_enabled = true;
        std::vector<LivoxPoint> points(10);
        for (std::size_t i = 0; i < points.size(); ++i) {
          points[i].x = 0.01f * (i + 1);
          points[i].tag = 0x10;
        }
        PointCloud result;
        preprocess_.Process(LidarScan{17, points}, &result);
        std::_Exit(result.empty() ? 0 : 1);
      },
      ::testing::ExitedWithCode(0), "");
}

}  // namespace
}  // namespace livo_atlas
