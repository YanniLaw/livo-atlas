#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <new>
#include <type_traits>

#include "livo_atlas/frontend/imu/imu_processor.h"

namespace livo_atlas {
namespace {

Imu MakeImu(double timestamp, double yaw_rate = 0) {
  return {timestamp, Eigen::Vector3d(0, 0, yaw_rate),
          Eigen::Vector3d(0, 0, -2)};
}

struct DeskewResult {
  FilterState state;
  PointCloud cloud;
};

DeskewResult RunDeskew(double epoch, int first_point = 0) {
  ImuProcessor processor;
  processor.SetInitializationSampleCount(2);
  processor.first_lidar_time = epoch;
  FilterState state;
  SynchronizedUpdate update;
  update.kind = UpdateKind::kLidarInertial;
  update.reference_time = epoch;
  update.timestamp = epoch + 2.0 / 64;
  PointCloud::Ptr raw(new PointCloud);
  update.cloud = raw;
  for (int i = 0; i <= 2; ++i)
    update.imu.push_back(MakeImu(epoch + i / 64.0, 2));
  PointCloud::Ptr cloud(new PointCloud);
  const double initialized_time = processor.Process(update, state, cloud);
  EXPECT_FALSE(processor.imu_need_init);
  EXPECT_DOUBLE_EQ(initialized_time, epoch + 2.0 / 64);
  state.vel_end = Vector3d::UnitX();
  update.imu.clear();
  for (int i = 3; i <= 8; ++i)
    update.imu.push_back(MakeImu(epoch + i / 64.0, 2));
  update.timestamp = epoch + 8.0 / 64;
  for (int i = first_point; i <= 8; ++i) {
    Point point{};
    point.x = 1;
    point.intensity = i;
    SetPointTimeOffsetMs(point, i * 1000.0 / 64);
    raw->push_back(point);
  }
  EXPECT_DOUBLE_EQ(processor.Process(update, state, cloud), update.timestamp);
  const double duration = 6.0 / 64;
  EXPECT_TRUE(state.rot_end.isApprox(Exp(Vector3d(0, 0, 2), duration), 1e-12));
  EXPECT_NEAR(state.pos_end.x(), duration, 1e-12);
  EXPECT_NEAR(state.vel_end.x(), 1, 1e-12);
  EXPECT_EQ(cloud->size(),
            static_cast<std::size_t>(9 - std::max(first_point, 2)));
  for (const auto& point : *cloud) {
    const double time = (point.intensity - 2) / 64.0;
    const Vector3d expected =
        state.rot_end.transpose() *
        (Exp(Vector3d(0, 0, 2), time) * Vector3d::UnitX() +
         Vector3d(time - duration, 0, 0));
    EXPECT_TRUE(Vector3d(point.x, point.y, point.z).isApprox(expected, 1e-6));
  }
  const FilterState before = state;
  const PointCloud result = *cloud;
  update.timestamp = epoch + 7.0 / 64;
  EXPECT_DOUBLE_EQ(processor.Process(update, state, cloud), epoch + 8.0 / 64);
  EXPECT_TRUE(cloud->empty());
  EXPECT_TRUE(state.rot_end.isApprox(before.rot_end, 0));
  EXPECT_TRUE(state.cov.isApprox(before.cov, 0));
  update.imu = {MakeImu(epoch + 9.0 / 64, 2), MakeImu(epoch + 10.0 / 64, 2)};
  raw->clear();
  update.timestamp = epoch + 10.0 / 64;
  EXPECT_DOUBLE_EQ(processor.Process(update, state, cloud), update.timestamp);
  EXPECT_TRUE(state.rot_end.isApprox(Exp(Vector3d(0, 0, 2), 8.0 / 64), 1e-12));
  return {before, result};
}

TEST(ImuMeasurementTest, DeskewIsInvariantToEpochShift) {
  for (int first_point : {0, 3}) {
    const auto small = RunDeskew(100, first_point);
    const auto unix_time = RunDeskew(1700000100, first_point);
    EXPECT_TRUE(small.state.rot_end.isApprox(unix_time.state.rot_end, 1e-8));
    EXPECT_TRUE(small.state.pos_end.isApprox(unix_time.state.pos_end, 1e-8));
    ASSERT_EQ(small.cloud.size(), unix_time.cloud.size());
    for (std::size_t i = 0; i < small.cloud.size(); ++i) {
      EXPECT_EQ(small.cloud[i].intensity, unix_time.cloud[i].intensity);
      EXPECT_NEAR(small.cloud[i].x, unix_time.cloud[i].x, 1e-8);
      EXPECT_NEAR(small.cloud[i].y, unix_time.cloud[i].y, 1e-8);
    }
  }
}

DeskewResult RunVariableRateDeskew(bool split) {
  ImuProcessor processor;
  processor.SetInitializationSampleCount(1);
  processor.first_lidar_time = 0;
  FilterState state;
  SynchronizedUpdate update;
  update.kind = UpdateKind::kLidarInertial;
  update.reference_time = 0;
  PointCloud::Ptr raw(new PointCloud), cloud(new PointCloud);
  update.cloud = raw;
  update.imu = {MakeImu(0)};
  processor.Process(update, state, cloud);
  EXPECT_FALSE(processor.imu_need_init);
  for (int i = 0; i <= (split ? 2 : 4); ++i) {
    Point point{};
    point.x = 1;
    point.intensity = i;
    SetPointTimeOffsetMs(point, i * 50);
    raw->push_back(point);
  }
  update.imu = {MakeImu(.1, 2)};
  update.timestamp = split ? .1 : .2;
  processor.Process(update, state, cloud);
  PointCloud result = *cloud;
  if (split) {
    const Matrix3d first_rotation = state.rot_end;
    raw->clear();
    for (int i = 3; i <= 4; ++i) {
      Point point{};
      point.x = 1;
      point.intensity = i;
      SetPointTimeOffsetMs(point, i * 50);
      raw->push_back(point);
    }
    update.imu.clear();
    update.timestamp = .2;
    processor.Process(update, state, cloud);
    for (auto& point : result) {
      const Vector3d transformed = state.rot_end.transpose() * first_rotation *
                                   Vector3d(point.x, point.y, point.z);
      point.x = transformed.x();
      point.y = transformed.y();
      point.z = transformed.z();
    }
    result += *cloud;
  }
  return {state, result};
}

TEST(ImuMeasurementTest, HoldsLastSampleAfterItsTimestamp) {
  const auto whole = RunVariableRateDeskew(false);
  const auto split = RunVariableRateDeskew(true);
  const Matrix3d expected_rotation = Exp(Vector3d(0, 0, 1), .3);
  EXPECT_TRUE(whole.state.rot_end.isApprox(expected_rotation, 1e-12));
  EXPECT_TRUE(whole.state.rot_end.isApprox(split.state.rot_end, 1e-12));
  ASSERT_EQ(whole.cloud.size(), 5u);
  ASSERT_EQ(split.cloud.size(), whole.cloud.size());
  for (std::size_t i = 0; i < whole.cloud.size(); ++i) {
    const double time = i * .05;
    const double yaw = time <= .1 ? time : .1 + 2 * (time - .1);
    const Vector3d expected =
        Exp(Vector3d(0, 0, 1), yaw - .3) * Vector3d::UnitX();
    EXPECT_NEAR(whole.cloud[i].x, expected.x(), 1e-6);
    EXPECT_NEAR(whole.cloud[i].y, expected.y(), 1e-6);
    EXPECT_NEAR(whole.cloud[i].x, split.cloud[i].x, 1e-6);
    EXPECT_NEAR(whole.cloud[i].y, split.cloud[i].y, 1e-6);
  }
}

TEST(ImuMeasurementTest, PreservesPointsAtNondyadicEpochBoundary) {
  for (const double epoch : {0., 1700000000.}) {
    SCOPED_TRACE(epoch);
    ImuProcessor processor;
    processor.SetInitializationSampleCount(1);
    processor.first_lidar_time = epoch;
    FilterState state;
    SynchronizedUpdate update;
    update.kind = UpdateKind::kLidarInertial;
    update.reference_time = epoch;
    PointCloud::Ptr raw(new PointCloud), cloud(new PointCloud);
    update.cloud = raw;
    update.timestamp = epoch + .002;
    update.imu = {MakeImu(update.timestamp, 2)};
    processor.Process(update, state, cloud);
    ASSERT_FALSE(processor.imu_need_init);
    for (int i = 1; i <= 4; ++i) {
      Point point{};
      point.x = 1;
      point.intensity = i;
      SetPointTimeOffsetMs(point, i);
      raw->push_back(point);
    }
    update.timestamp = epoch + .004;
    update.imu = {MakeImu(update.timestamp, 2)};
    processor.Process(update, state, cloud);
    ASSERT_EQ(cloud->size(), 3u);
    EXPECT_EQ(cloud->front().intensity, 2);
    // The equality point is exactly the starting pose, with zero extrapolation.
    const Vector3d first = state.rot_end.transpose() * Vector3d::UnitX();
    EXPECT_NEAR(cloud->front().x, first.x(), 1e-7);
    EXPECT_NEAR(cloud->front().y, first.y(), 1e-7);
  }
}

TEST(ImuMeasurementTest, LidarOnlyUsesEndTimeAndRejectsCoveredPrefix) {
  ImuProcessor processor;
  processor.DisableImu();
  FilterState state;
  state.vel_end = Vector3d::UnitX();
  SynchronizedUpdate update;
  update.kind = UpdateKind::kLidarOnly;
  update.reference_time = 0;
  update.scan_start_time = 0;
  update.timestamp = .2;
  PointCloud::Ptr raw(new PointCloud), cloud(new PointCloud);
  update.cloud = raw;
  for (int offset : {0, 100, 200}) {
    Point point{};
    point.x = 1;
    SetPointTimeOffsetMs(point, offset);
    raw->push_back(point);
  }
  processor.Process(update, state, cloud);
  EXPECT_NEAR(state.pos_end.x(), .2, 1e-12);
  ASSERT_EQ(cloud->size(), 3u);
  EXPECT_NEAR(cloud->front().x, .8, 1e-6);
  raw->clear();
  for (int offset : {0, 50, 100, 125, 150}) {
    Point point{};
    point.x = 1;
    point.intensity = offset;
    SetPointTimeOffsetMs(point, offset);
    raw->push_back(point);
  }
  update.reference_time = .1;
  update.scan_start_time = .1;
  update.timestamp = .25;
  processor.Process(update, state, cloud);
  EXPECT_NEAR(state.pos_end.x(), .25, 1e-12);
  ASSERT_EQ(cloud->size(), 3u);
  EXPECT_EQ(cloud->front().intensity, 100);
  EXPECT_NEAR(cloud->front().x, .95, 1e-6);
  EXPECT_EQ(cloud->back().intensity, 150);
  EXPECT_FLOAT_EQ(cloud->back().x, 1);
}

TEST(ImuMeasurementTest, InitializationNormalizesRawAccelerationInAlgorithm) {
  ImuProcessor process;
  process.first_lidar_time = 0;
  process.SetInitializationSampleCount(
      1000);  // Keep the legacy file writer inactive.
  FilterState state;
  SynchronizedUpdate input;
  input.kind = UpdateKind::kLidarInertial;
  input.cloud.reset(new PointCloud);
  input.imu = {MakeImu(0), MakeImu(0.01), MakeImu(0.02)};
  input.timestamp = 0.02;
  PointCloud::Ptr output(new PointCloud());
  process.Process(input, state, output);
  EXPECT_DOUBLE_EQ(process.IMU_mean_acc_norm, 2);
  EXPECT_TRUE(state.gravity.isApprox(Eigen::Vector3d(0, 0, 9.81), 1e-15));
  EXPECT_TRUE(state.cov.allFinite());
  EXPECT_TRUE(process.imu_need_init);
}

TEST(ImuMeasurementTest, PropagationCarriesTheLastSampleAcrossFrames) {
  ImuProcessor process;
  process.first_lidar_time = 0;
  process.SetInitializationSampleCount(1000);
  FilterState state;
  SynchronizedUpdate input;
  input.kind = UpdateKind::kLidarInertial;
  input.cloud.reset(new PointCloud);
  input.imu = {MakeImu(0)};
  PointCloud::Ptr output(new PointCloud());
  process.Process(input, state, output);

  // Exercise propagation without crossing the legacy file-opening branch.
  process.imu_need_init = false;
  input.imu.clear();
  input.timestamp = 0.1;
  input.reference_time = process.Process(input, state, output);
  input.imu = {MakeImu(0.2, 2)};
  input.timestamp = 0.2;
  input.reference_time = process.Process(input, state, output);
  EXPECT_NEAR(std::atan2(state.rot_end(1, 0), state.rot_end(0, 0)), 0.1, 1e-12);
  input.imu = {MakeImu(0.3, 4)};
  input.timestamp = 0.3;
  input.reference_time = process.Process(input, state, output);
  EXPECT_NEAR(std::atan2(state.rot_end(1, 0), state.rot_end(0, 0)), 0.4, 1e-12);
  EXPECT_NEAR(state.pos_end.norm(), 0, 1e-12);
  EXPECT_NEAR(state.vel_end.norm(), 0, 1e-12);
  EXPECT_TRUE(state.cov.allFinite());
  EXPECT_DOUBLE_EQ(input.reference_time, 0.3);
}

TEST(ImuMeasurementTest, FirstPropagationDoesNotDependOnPreviousStorageBytes) {
  std::aligned_storage_t<sizeof(ImuProcessor), alignof(ImuProcessor)> storage;
  std::memset(&storage, 0x7f, sizeof(storage));
  const auto destroy = [](ImuProcessor* process) { process->~ImuProcessor(); };
  std::unique_ptr<ImuProcessor, decltype(destroy)> process(
      new (&storage) ImuProcessor(), destroy);
  process->first_lidar_time = 0;
  process->SetInitializationSampleCount(1000);
  FilterState state;
  SynchronizedUpdate input;
  input.kind = UpdateKind::kLidarInertial;
  input.cloud.reset(new PointCloud);
  input.imu = {MakeImu(0)};
  PointCloud::Ptr output(new PointCloud());
  process->Process(input, state, output);
  process->imu_need_init = false;
  input.imu = {MakeImu(0.2, 2)};
  input.timestamp = 0.2;
  process->Process(input, state, output);
  // Average yaw rate 1 rad/s for 0.2 s, even in reused nonzero storage.
  EXPECT_NEAR(std::atan2(state.rot_end(1, 0), state.rot_end(0, 0)), 0.2, 1e-12);
}

TEST(ImuMeasurementTest, LidarOnlyRejectsCoveredTargetsAndResumes) {
  ImuProcessor processor;
  processor.DisableImu();
  FilterState state;
  state.vel_end = Vector3d::UnitX();
  state.bias_g = Vector3d::UnitZ();
  SynchronizedUpdate update;
  update.kind = UpdateKind::kLidarOnly;
  update.scan_start_time = 100.375;
  update.timestamp = 100.5;
  PointCloud::Ptr raw(new PointCloud);
  for (int i = 0; i < 3; ++i) {
    Point point{};
    point.x = i + 1;
    SetPointTimeOffsetMs(point, i * 62.5);
    raw->push_back(point);
  }
  update.cloud = raw;
  PointCloud::Ptr cloud(new PointCloud);
  EXPECT_DOUBLE_EQ(processor.Process(update, state, cloud), 100.5);
  const FilterState before = state;
  update.scan_start_time = 100.3125;
  update.timestamp = 100.4375;
  EXPECT_DOUBLE_EQ(processor.Process(update, state, cloud), 100.5);
  EXPECT_TRUE(cloud->empty());
  EXPECT_TRUE(state.pos_end.isApprox(before.pos_end, 0));
  EXPECT_TRUE(state.rot_end.isApprox(before.rot_end, 0));
  EXPECT_TRUE(state.cov.isApprox(before.cov, 0));
  update.scan_start_time = 100.5;
  update.timestamp = 100.625;
  EXPECT_DOUBLE_EQ(processor.Process(update, state, cloud), 100.625);
  EXPECT_NEAR(state.pos_end.x(), before.pos_end.x() + .125, 1e-12);
}

TEST(ImuMeasurementTest, LidarOnlyDeskewDoesNotInheritPreviousSensorModel) {
  std::aligned_storage_t<sizeof(ImuProcessor), alignof(ImuProcessor)> storage;
  auto* previous = new (&storage) ImuProcessor();
  previous->lidar_type = kDepthCamera;
  previous->~ImuProcessor();
  const auto destroy = [](ImuProcessor* process) { process->~ImuProcessor(); };
  std::unique_ptr<ImuProcessor, decltype(destroy)> process(
      new (&storage) ImuProcessor(), destroy);
  process->DisableImu();
  FilterState state;
  state.vel_end = Eigen::Vector3d(1, 0, 0);
  SynchronizedUpdate input;
  input.kind = UpdateKind::kLidarOnly;
  input.scan_start_time = 100;
  input.timestamp = 100.125;
  PointCloud::Ptr cloud(new PointCloud);
  for (int i = 0; i < 3; ++i) {
    Point point{};
    point.x = i + 1;
    point.curvature = i * 62.5;
    cloud->push_back(point);
  }
  input.cloud = cloud;
  PointCloud::Ptr output(new PointCloud);
  process->Process(input, state, output);
  ASSERT_EQ(output->size(), 3);
  EXPECT_FLOAT_EQ(output->points.front().x, 0.875F);
  // The middle return precedes the scan end by 62.5 ms at 1 m/s.
  EXPECT_FLOAT_EQ(output->points[1].x, 1.9375F);
}

}  // namespace
}  // namespace livo_atlas
