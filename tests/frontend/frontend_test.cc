#include "livo_atlas/frontend/frontend.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <future>
#include <limits>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "installed_consumer/scenario.h"
#include "livo_atlas/frontend/imu/imu_processor.h"
#include "livo_atlas/mapping/voxel_map.h"

namespace livo_atlas {
namespace {

FrontendOptions MakeOptions() {
  FrontendOptions options;
  options.calibration.camera.model = "Pinhole";
  options.calibration.camera.width = 512;
  options.calibration.camera.height = 512;
  options.calibration.camera.fx = 200;
  options.calibration.camera.fy = 200;
  options.calibration.camera.cx = 256;
  options.calibration.camera.cy = 256;
  return options;
}

TEST(VoxelPlaneTest, RejectsDegeneratePoints) {
  int next_plane_id = 0;
  VoxelOctreeNode node(0, 0, 3, 50, 0.01f, next_plane_id);
  const std::vector<std::vector<Eigen::Vector3d>> cases{
      {},
      std::vector<Eigen::Vector3d>(6, Eigen::Vector3d(1, 2, 3)),
      {{-2, 0, 0}, {-1, 0, 0}, {0, 0, 0}, {1, 0, 0}, {2, 0, 0}},
      {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}}};
  for (const auto& positions : cases) {
    SCOPED_TRACE(positions.size());
    std::vector<PointWithCovariance> points;
    for (const auto& position : positions) {
      PointWithCovariance point;
      point.point_w = position;
      point.var.setIdentity();
      points.push_back(point);
    }
    node.InitializePlane(points, node.plane_ptr_);
    EXPECT_FALSE(node.plane_ptr_->is_plane_);
    EXPECT_TRUE(node.plane_ptr_->normal_.allFinite());
    EXPECT_TRUE(node.plane_ptr_->plane_var_.allFinite());
  }
}

TEST(VoxelMapTest, KeysUseFloorAtNegativeBoundaries) {
  for (const double value : {-0.75, -0.5, -0.25, 0., 0.5}) {
    const auto expected = static_cast<std::int64_t>(std::floor(value / 0.5));
    const auto key = VoxelKey(Eigen::Vector3d(value, -value, value), 0.5);
    EXPECT_EQ(key.x, expected);
    EXPECT_EQ(key.y, static_cast<std::int64_t>(std::floor(-value / 0.5)));
    EXPECT_EQ(key.z, expected);
  }
}

TEST(VoxelPlaneTest, FitIsTranslationInvariant) {
  int next_plane_id = 0;
  VoxelOctreeNode node(0, 0, 3, 50, 0.01f, next_plane_id);
  std::vector<VoxelPlane> planes;
  for (const Eigen::Vector3d offset :
       {Eigen::Vector3d::Zero().eval(), Eigen::Vector3d(1e6, -2e6, 3e6)}) {
    std::vector<PointWithCovariance> points;
    for (int x = -2; x <= 2; ++x) {
      for (int y = -2; y <= 2; ++y) {
        PointWithCovariance point;
        point.point_w = offset + Eigen::Vector3d(x * 0.125, y * 0.25,
                                                 x * 0.03125 + y * 0.0625);
        point.var = Eigen::Matrix3d::Identity() * 1e-4;
        points.push_back(point);
      }
    }
    node.InitializePlane(points, node.plane_ptr_);
    ASSERT_TRUE(node.plane_ptr_->is_plane_);
    ASSERT_TRUE(node.plane_ptr_->plane_var_.allFinite());
    planes.push_back(*node.plane_ptr_);
  }
  EXPECT_NEAR(std::abs(planes[0].normal_.dot(planes[1].normal_)), 1, 1e-8);
  EXPECT_NEAR(planes[0].radius_, planes[1].radius_, 1e-8);
  EXPECT_TRUE(planes[0].covariance_.isApprox(planes[1].covariance_, 1e-8));
}

TEST(FrontendTest, RejectsNonpositiveOpenmpBudget) {
  for (const int threads : {0, -1}) {
    auto options = MakeOptions();
    options.openmp_threads = threads;
    EXPECT_THROW((void)Frontend(options), std::invalid_argument);
  }
}

TEST(FrontendTest, DifferentInstanceBudgetsPreserveOpenmpDefaults) {
#ifdef _OPENMP
  const int previous = omp_get_max_threads();
#endif
  for (const int threads : {1, 4, 2, 1}) {
    SCOPED_TRACE(threads);
    EXPECT_TRUE(test_data::RunFrontendScenario(
        FrontendMode::kLidarInertialVisual, 4, threads));
#ifdef _OPENMP
    EXPECT_EQ(omp_get_max_threads(), previous);
#endif
  }
}

void InitializeTestPlane(VoxelOctreeNode& voxel) {
  for (double& coordinate : voxel.voxel_center_) coordinate = 0.5;
  voxel.quater_length_ = 0.25f;
  auto& plane = *voxel.plane_ptr_;
  plane.center_ = Eigen::Vector3d(0.5, 0.5, 0.25);
  plane.normal_ = Eigen::Vector3d::UnitZ();
  plane.d_ = -0.25f;
  plane.radius_ = 1.0f;
  plane.is_plane_ = true;
}

TEST(VoxelMapTest, ResidualsFollowInputOrderAsPointCountChanges) {
  struct Scan {
    std::vector<float> points;
    std::vector<float> matches;
  };
  const Scan scans[] = {
      {{0.75, 0.25, 1.25, 1.75, 2.0, 0.5, 1.5, 1.375},
       {0.75, 0.25, 1.25, 1.75, 0.5, 1.5, 1.375}},
      {{2.0, 0.375}, {0.375}},
      {{}, {}},
      {{0.125, 2.0, 0.75, 2.0, 0.5}, {0.125, 0.75, 0.5}},
      {{2.0, 2.0, 2.0, 2.0, 2.0}, {}},
  };
  int next_plane_id = 0;
  VoxelOctreeNode voxel(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(voxel);
  VoxelOctreeNode second_voxel(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(second_voxel);
  second_voxel.voxel_center_[0] = 1.5;
  second_voxel.plane_ptr_->center_.x() = 1.5;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
      {VOXEL_LOCATION(0, 0, 0), &voxel},
      {VOXEL_LOCATION(1, 0, 0), &second_voxel}};
  VoxelMapOptions options;
  options.max_voxel_size_ = 1.0;
  options.max_iterations_ = 5;
  for (const int threads : {1, 2}) {
    SCOPED_TRACE(threads);
    VoxelMapManager map(options, threads);
    map.voxel_map_ = voxels;
    map.extR_.setIdentity();
    map.extT_.setZero();
    FilterState propagated;
    std::size_t maximum_points = 0;
    for (const auto& scan : scans) {
      SCOPED_TRACE(scan.points.size());
      maximum_points = std::max(maximum_points, scan.points.size());
      for (auto& point : map.pv_list_) {
        point.point_i.setOnes();
        point.var_nostate.setOnes();
        point.point_crossmat.setOnes();
        point.normal.setOnes();
      }
      map.feats_down_body_->clear();
      for (const float x : scan.points) {
        Point point{};
        point.x = x;
        point.y = 0.5f;
        point.z = 0.25f;
        map.feats_down_body_->push_back(point);
      }
      map.feats_down_size_ = static_cast<int>(scan.points.size());
      map.state_ = propagated;
      LioEstimationTiming timing;
      map.EstimateState(propagated, &timing);
      EXPECT_EQ(timing.iterations, 2);
      ASSERT_EQ(map.pv_list_.size(), scan.points.size());
      EXPECT_GE(map.pv_list_.capacity(), maximum_points);
      for (std::size_t i = 0; i < map.pv_list_.size(); ++i) {
        const auto& point = map.pv_list_[i];
        EXPECT_TRUE(point.point_i.isZero(0.0));
        EXPECT_TRUE(point.var_nostate.isZero(0.0));
        EXPECT_TRUE(point.point_crossmat.isZero(0.0));
        if (scan.points[i] == 2.0f) {
          EXPECT_TRUE(point.normal.isZero(0.0));
        } else {
          EXPECT_TRUE(point.normal.isApprox(Eigen::Vector3d::UnitZ(), 0.0));
        }
      }
      const auto& residuals = map.ptpl_list_;
      ASSERT_EQ(residuals.size(), scan.matches.size());
      for (std::size_t i = 0; i < residuals.size(); ++i) {
        EXPECT_DOUBLE_EQ(residuals[i].point_w_.x(), scan.matches[i]);
        const double center_x = scan.matches[i] < 1.0f ? 0.5 : 1.5;
        EXPECT_DOUBLE_EQ(residuals[i].center_.x(), center_x);
        EXPECT_FLOAT_EQ(residuals[i].dis_to_plane_, 0.0f);
      }
    }
  }
}

TEST(VoxelMapTest, ResidualsUseTheLastIterationAtTheLimit) {
  int next_plane_id = 0;
  VoxelOctreeNode voxel(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(voxel);
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
      {VOXEL_LOCATION(0, 0, 0), &voxel}};
  VoxelMapOptions options;
  options.max_voxel_size_ = 1.0;
  options.max_iterations_ = 1;
  VoxelMapManager map(options, 2);
  map.voxel_map_ = voxels;
  map.extR_.setIdentity();
  map.extT_.setZero();
  Point point{};
  point.x = 2.0f;
  point.y = 0.5f;
  point.z = 0.28125f;
  map.feats_down_body_->push_back(point);
  point.x = 0.5f;
  map.feats_down_body_->push_back(point);
  map.feats_down_size_ = 2;

  FilterState propagated;
  map.state_ = propagated;
  LioEstimationTiming timing;
  map.EstimateState(propagated, &timing);
  EXPECT_EQ(timing.iterations, 1);
  ASSERT_EQ(map.ptpl_list_.size(), 1);
  EXPECT_DOUBLE_EQ(map.ptpl_list_.front().point_w_.z(), point.z);
  const Eigen::Vector3d body_point(point.x, point.y, point.z);
  pcl::PointCloud<pcl::PointXYZI>::Ptr world_points(
      new pcl::PointCloud<pcl::PointXYZI>);
  map.TransformLidar(map.state_.rot_end, map.state_.pos_end,
                     map.feats_down_body_, world_points);
  ASSERT_EQ(world_points->size(), 2);
  const auto& world_point = world_points->points.back();
  const Eigen::Vector3d expected_world(world_point.x, world_point.y,
                                      world_point.z);
  ASSERT_LT(std::abs(expected_world.z() - 0.25), std::abs(point.z - 0.25));

  map.config_setting_.max_iterations_ = 2;
  map.state_ = propagated;
  map.EstimateState(propagated, &timing);
  EXPECT_EQ(timing.iterations, 2);
  ASSERT_EQ(map.ptpl_list_.size(), 1);
  EXPECT_TRUE(map.ptpl_list_.front().point_b_.isApprox(body_point, 0.0));
  EXPECT_TRUE(map.ptpl_list_.front().point_w_.isApprox(expected_world, 0.0));
}

TEST(VoxelMapTest, ResidualsFollowPointsAcrossRootVoxels) {
  int next_plane_id = 0;
  VoxelOctreeNode lower(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(lower);
  lower.plane_ptr_->center_.z() = 1.0625;
  lower.plane_ptr_->d_ = -1.0625f;
  VoxelOctreeNode upper(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(upper);
  upper.voxel_center_[2] = 1.5;
  upper.plane_ptr_->center_.z() = 1.125;
  upper.plane_ptr_->d_ = -1.125f;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
      {VOXEL_LOCATION(0, 0, 0), &lower},
      {VOXEL_LOCATION(0, 0, 1), &upper}};
  VoxelMapOptions options;
  options.max_voxel_size_ = 1.0;
  options.max_iterations_ = 2;
  for (const int threads : {1, 2}) {
    SCOPED_TRACE(threads);
    VoxelMapManager map(options, threads);
    map.voxel_map_ = voxels;
    map.extR_.setIdentity();
    map.extT_.setZero();
    for (const float x : {0.5f, 0.75f}) {
      Point point{};
      point.x = x;
      point.y = 0.5f;
      point.z = 0.984375f;
      map.feats_down_body_->push_back(point);
    }
    map.feats_down_size_ = 2;

    FilterState propagated;
    map.state_ = propagated;
    LioEstimationTiming timing;
    map.EstimateState(propagated, &timing);

    EXPECT_EQ(timing.iterations, 2);
    ASSERT_EQ(map.ptpl_list_.size(), 2);
    for (const auto& residual : map.ptpl_list_) {
      EXPECT_LT(residual.point_b_.z(), 1.0);
      EXPECT_GT(residual.point_w_.z(), 1.0);
      EXPECT_DOUBLE_EQ(residual.center_.z(), 1.125);
    }
  }
}

TEST(VoxelMapTest, NeighborSelectionUsesMetricCoordinatesAtEveryResolution) {
  for (double size : {0.25, 0.5, 1.0, 2.0}) {
    for (int cell : {0, -1}) {
      SCOPED_TRACE(size);
      SCOPED_TRACE(cell);
      int next_plane_id = 0;
      VoxelOctreeNode primary(0, 0, 3, 10, 0.01f, next_plane_id);
      VoxelOctreeNode neighbor(0, 0, 3, 10, 0.01f, next_plane_id);
      InitializeTestPlane(primary);
      InitializeTestPlane(neighbor);
      primary.plane_ptr_->is_plane_ = false;
      for (int axis = 0; axis < 3; ++axis) {
        primary.voxel_center_[axis] = (cell + 0.5) * size;
      }
      primary.quater_length_ = size / 4;
      neighbor.plane_ptr_->center_ =
          Eigen::Vector3d(cell + 1.5, cell + 0.5, cell + 0.5) * size;
      neighbor.plane_ptr_->d_ = -(cell + 0.5) * size;
      neighbor.plane_ptr_->radius_ = 2 * size;
      std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
          {VOXEL_LOCATION(cell, cell, cell), &primary},
          {VOXEL_LOCATION(cell + 1, cell, cell), &neighbor}};
      VoxelMapOptions options;
      options.max_voxel_size_ = size;
      VoxelMapManager map(options);
      map.voxel_map_ = voxels;
      std::vector<PointWithCovariance> points(1);
      points.front().point_w =
          Eigen::Vector3d(cell + 0.875, cell + 0.5, cell + 0.5) * size;
      points.front().point_b = points.front().point_w;
      points.front().var = Eigen::Matrix3d::Identity() * .001;
      std::vector<PointPlaneMatch> matches;
      map.BuildResidualListOMP(points, matches);
      ASSERT_EQ(matches.size(), 1u);
      EXPECT_TRUE(matches.front().center_.isApprox(neighbor.plane_ptr_->center_,
                                                   1e-12));
      map.voxel_map_.erase(VOXEL_LOCATION(cell + 1, cell, cell));
      map.BuildResidualListOMP(points, matches);
      EXPECT_TRUE(matches.empty());
    }
  }
}

TEST(VoxelMapTest, PlaneIdentifiersAreIndependentAndStableAcrossInstances) {
  const auto build = [] {
    VoxelMapOptions options;
    options.max_voxel_size_ = 1;
    options.max_layer_ = 0;
    options.layer_init_num_ = {3};
    VoxelMapManager map(options);
    std::vector<PointWithCovariance> points;
    for (int cell = 0; cell < 2; ++cell) {
      for (int x = 0; x < 3; ++x) {
        for (int y = 0; y < 3; ++y) {
          PointWithCovariance point;
          point.point_w = Eigen::Vector3d(cell + .1 + .1 * x, .1 + .1 * y, .2);
          point.var = Eigen::Matrix3d::Identity() * .001;
          points.push_back(point);
        }
      }
    }
    map.UpdateVoxelMap(points);
    std::set<int> before;
    for (const auto& entry : map.voxel_map_)
      before.insert(entry.second->plane_ptr_->id_);
    EXPECT_EQ(before, (std::set<int>{0, 1}));
    map.UpdateVoxelMap(points);
    std::set<int> after;
    for (const auto& entry : map.voxel_map_)
      after.insert(entry.second->plane_ptr_->id_);
    EXPECT_EQ(before, after);
    for (const auto& entry : map.voxel_map_) delete entry.second;
    return after;
  };
  auto first = std::async(std::launch::async, build);
  auto second = std::async(std::launch::async, build);
  EXPECT_EQ(first.get(), second.get());
}

TEST(VoxelMapTest, ResidualMeasurementCovarianceUsesLidarRotation) {
  VoxelMapOptions options;
  options.max_iterations_ = 1;
  for (double angle : {0.0, 1.5707963267948966}) {
    for (double yaw : {0.0, 0.4}) {
      std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels;
      VoxelMapManager map(options);
      map.voxel_map_ = voxels;
      map.extR_ =
          Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      map.extT_ = Eigen::Vector3d(0.3, -0.1, 0.2);
      Point point{};
      point.x = 1;
      point.y = 0.25;
      point.z = 0.5;
      map.feats_down_body_->push_back(point);
      map.feats_down_size_ = 1;
      FilterState propagated;
      propagated.rot_end =
          Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()).toRotationMatrix();
      propagated.pos_end = Eigen::Vector3d(4, -2, 3);
      map.state_ = propagated;
      map.EstimateState(propagated);
      ASSERT_EQ(map.pv_list_.size(), 1u);
      const Eigen::Matrix3d rotation = propagated.rot_end * map.extR_;
      const Eigen::Matrix3d cross = map.cross_mat_list_.front();
      const Eigen::Matrix3d expected =
          rotation * map.body_cov_list_.front() * rotation.transpose() +
          (-cross) * propagated.cov.block<3, 3>(0, 0) * (-cross.transpose()) +
          propagated.cov.block<3, 3>(3, 3);
      EXPECT_TRUE(map.pv_list_.front().var.isApprox(expected, 1e-12));
      EXPECT_TRUE(map.pv_list_.front().var.isApprox(
          map.pv_list_.front().var.transpose(), 1e-12));
      EXPECT_TRUE(map.pv_list_.front().var.allFinite());
    }
  }
}

TEST(VoxelMapTest, ResidualCovarianceUsesEachScanState) {
  int next_plane_id = 0;
  VoxelOctreeNode voxel(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(voxel);
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
      {VOXEL_LOCATION(0, 0, 0), &voxel}};
  VoxelMapOptions options;
  options.max_voxel_size_ = 1.0;
  options.max_iterations_ = 1;
  VoxelMapManager map(options);
  map.voxel_map_ = voxels;
  map.extR_ =
      Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  map.extT_ = Eigen::Vector3d(0.01, -0.02, 0.005);
  Point point{};
  point.x = 0.5f;
  point.y = 0.5f;
  point.z = 0.28125f;
  map.feats_down_body_->push_back(point);
  map.feats_down_size_ = 1;

  for (const double xy_covariance : {0.001, -0.002}) {
    SCOPED_TRACE(xy_covariance);
    FilterState propagated;
    propagated.rot_end =
        Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitY()).toRotationMatrix();
    propagated.cov(0, 1) = xy_covariance;
    propagated.cov(1, 0) = xy_covariance;
    map.state_ = propagated;

    map.EstimateState(map.state_);

    ASSERT_EQ(map.pv_list_.size(), 1);
    ASSERT_EQ(map.ptpl_list_.size(), 1);
    const Eigen::Matrix3d& cross = map.cross_mat_list_.front();
    const Eigen::Matrix3d& body_covariance = map.body_cov_list_.front();
    const Eigen::Matrix3d rotation_covariance =
        propagated.cov.block<3, 3>(0, 0);
    const Eigen::Matrix3d translation_covariance =
        propagated.cov.block<3, 3>(3, 3);
    const Eigen::Matrix3d lidar_rotation = propagated.rot_end * map.extR_;
    const Eigen::Matrix3d expected =
        lidar_rotation * body_covariance * lidar_rotation.transpose() +
        (-cross) * rotation_covariance * (-cross.transpose()) +
        translation_covariance;
    EXPECT_TRUE((map.pv_list_.front().var.array() == expected.array()).all());
    EXPECT_FALSE(map.state_.cov.isApprox(propagated.cov, 0.0));
  }
}

TEST(VoxelMapTest, TransformResetsMetadataAsPointCountChanges) {
  VoxelMapOptions options;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels;
  VoxelMapManager map(options);
  map.voxel_map_ = voxels;
  map.extR_ =
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()).toRotationMatrix();
  map.extT_ = Eigen::Vector3d(0.01, -0.02, 0.03);
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d translation(1.0, 2.0, 3.0);
  PointCloud::Ptr input(new PointCloud);
  pcl::PointCloud<pcl::PointXYZI>::Ptr world(
      new pcl::PointCloud<pcl::PointXYZI>);
  const pcl::PointCloud<pcl::PointXYZI> empty;
  for (const std::size_t size : {8, 2, 0, 16, 3, 0}) {
    SCOPED_TRACE(size);
    input->clear();
    for (std::size_t i = 0; i < size; ++i) {
      Point point{};
      point.x = static_cast<float>(i) * 0.25f;
      point.y = -0.5f;
      point.z = 0.75f;
      point.intensity = static_cast<float>(i) + 2.5f;
      input->push_back(point);
    }
    world->header.seq = 7;
    world->header.stamp = 123;
    world->header.frame_id = "previous_frame";
    world->width = 7;
    world->height = 9;
    world->is_dense = false;
    world->sensor_origin_.setOnes();
    world->sensor_orientation_.coeffs().setOnes();

    map.TransformLidar(rotation, translation, input, world);

    ASSERT_EQ(world->size(), size);
    EXPECT_EQ(world->header.seq, empty.header.seq);
    EXPECT_EQ(world->header.stamp, empty.header.stamp);
    EXPECT_EQ(world->header.frame_id, empty.header.frame_id);
    EXPECT_EQ(world->width, empty.width);
    EXPECT_EQ(world->height, empty.height);
    EXPECT_EQ(world->is_dense, empty.is_dense);
    EXPECT_TRUE(world->sensor_origin_.isApprox(empty.sensor_origin_, 0.0f));
    EXPECT_TRUE(
        world->sensor_orientation_.isApprox(empty.sensor_orientation_, 0.0f));
    for (std::size_t i = 0; i < size; ++i) {
      const auto& point = input->points[i];
      Eigen::Vector3d expected(point.x, point.y, point.z);
      expected = rotation * (map.extR_ * expected + map.extT_) + translation;
      const auto& transformed = world->points[i];
      EXPECT_FLOAT_EQ(transformed.x, static_cast<float>(expected.x()));
      EXPECT_FLOAT_EQ(transformed.y, static_cast<float>(expected.y()));
      EXPECT_FLOAT_EQ(transformed.z, static_cast<float>(expected.z()));
      EXPECT_FLOAT_EQ(transformed.intensity, point.intensity);
    }
  }
}

TEST(VoxelMapTest, NonidentityCalibrationUsesPropagationStatePerIteration) {
  // Reference values from 3d3fc80 cover zero-z points and an aliased state.
  const double expected[2][6] = {
      {-0.0096234380208539624, 0.003814020689309027,
       -0.0054334485550972499, 0.0090688961380640497,
       0.0046146797295361997, 0.001869317645907671},
      {-0.0078361794264194019, 0.0048793744505431025,
       -0.00046058193553280319, 0.0090638753801553801,
       0.0046129283165598127, 0.0018778576039261542}};
  for (const bool use_state_alias : {false, true}) {
    SCOPED_TRACE(use_state_alias);
    int next_plane_id = 0;
    VoxelOctreeNode voxel(0, 0, 3, 10, 0.01f, next_plane_id);
    InitializeTestPlane(voxel);
    voxel.plane_ptr_->plane_var_.setIdentity();
    voxel.plane_ptr_->plane_var_ *= 0.0001;
    std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
        {VOXEL_LOCATION(0, 0, 0), &voxel}};
    VoxelMapOptions options;
    options.max_voxel_size_ = 1.0;
    options.max_iterations_ = 3;
    VoxelMapManager map(options);
    map.voxel_map_ = voxels;
    map.extR_ =
        Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    map.extT_ = Eigen::Vector3d(0.02, 0.01, 0.26);
    for (const float x : {0.25f, 0.5f, 0.75f}) {
      Point point{};
      point.x = x;
      point.y = 0.25f;
      point.z = 0.0f;
      map.feats_down_body_->push_back(point);
    }
    map.feats_down_size_ = 3;
    FilterState propagated;
    propagated.rot_end =
        Eigen::AngleAxisd(0.01, Eigen::Vector3d::UnitX()).toRotationMatrix();
    propagated.pos_end = Eigen::Vector3d(0.01, 0.02, 0.005);
    map.state_ = propagated;
    map.state_.rot_end =
        Eigen::AngleAxisd(0.03, Eigen::Vector3d::UnitY()).toRotationMatrix();
    map.state_.pos_end.z() = 0.01;

    LioEstimationTiming timing;
    map.EstimateState(use_state_alias ? map.state_ : propagated, &timing);

    EXPECT_EQ(timing.iterations, 3);
    ASSERT_EQ(map.ptpl_list_.size(), 3);
    for (const auto& match : map.ptpl_list_) {
      EXPECT_DOUBLE_EQ(match.point_b_.z(), 0.0);
    }
    const auto& reference = expected[use_state_alias];
    EXPECT_NEAR(map.state_.pos_end.z(), reference[0], 1e-12);
    EXPECT_NEAR(map.state_.rot_end(0, 2), reference[1], 1e-12);
    EXPECT_NEAR(map.state_.rot_end(1, 2), reference[2], 1e-12);
    EXPECT_NEAR(map.state_.cov(0, 0), reference[3], 1e-12);
    EXPECT_NEAR(map.state_.cov(1, 1), reference[4], 1e-12);
    EXPECT_NEAR(map.state_.cov(5, 5), reference[5], 1e-12);
  }
}

TEST(VoxelMapTest, BestPlaneUsesStrictProbabilityOrder) {
  int next_plane_id = 0;
  VoxelOctreeNode root(1, 0, 3, 10, 0.01f, next_plane_id);
  for (const int index : {0, 3, 7}) {
    root.leaves_[index] =
        new VoxelOctreeNode(1, 1, 3, 10, 0.01f, next_plane_id);
    InitializeTestPlane(*root.leaves_[index]);
  }
  auto& best = *root.leaves_[3]->plane_ptr_;
  best.center_.z() = 0.3125;
  best.d_ = -0.3125f;
  auto& equal = *root.leaves_[7]->plane_ptr_;
  equal.center_ = Eigen::Vector3d(0.625, 0.5, 0.3125);
  equal.d_ = best.d_;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels;
  VoxelMapOptions options;
  VoxelMapManager map(options);
  map.voxel_map_ = voxels;
  PointWithCovariance point;
  point.point_b = Eigen::Vector3d(0.5, 0.5, 0.3125);
  point.point_w = point.point_b;
  point.var = Eigen::Matrix3d::Identity() * 0.01;
  point.body_var = Eigen::Matrix3d::Identity() * 0.02;
  bool matched = false;
  double probability = 0.0;
  PointPlaneMatch residual{};

  map.BuildSingleResidual(point, &root, 0, matched, probability, residual);

  ASSERT_TRUE(matched);
  EXPECT_DOUBLE_EQ(probability, 1.0 / std::sqrt(point.var(2, 2)));
  EXPECT_EQ(residual.layer_, 1);
  EXPECT_TRUE(residual.point_b_.isApprox(point.point_b, 0.0));
  EXPECT_TRUE(residual.point_w_.isApprox(point.point_w, 0.0));
  EXPECT_TRUE(residual.body_cov_.isApprox(point.body_var, 0.0));
  EXPECT_TRUE(residual.plane_var_.isApprox(best.plane_var_, 0.0));
  EXPECT_TRUE(residual.center_.isApprox(best.center_, 0.0));
  EXPECT_TRUE(residual.normal_.isApprox(best.normal_, 0.0));
  EXPECT_TRUE(point.normal.isApprox(best.normal_, 0.0));
  EXPECT_DOUBLE_EQ(residual.d_, best.d_);
  EXPECT_FLOAT_EQ(residual.dis_to_plane_, 0.0f);

  // A gate pass still reports a match when the caller already has a better score.
  const Eigen::Vector3d previous_normal(1.0, 2.0, 3.0);
  const Eigen::Vector3d previous_center(4.0, 5.0, 6.0);
  point.normal = previous_normal;
  residual.center_ = previous_center;
  probability = 20.0;
  matched = false;
  map.BuildSingleResidual(point, &root, 0, matched, probability, residual);
  EXPECT_TRUE(matched);
  EXPECT_DOUBLE_EQ(probability, 20.0);
  EXPECT_TRUE(point.normal.isApprox(previous_normal, 0.0));
  EXPECT_TRUE(residual.center_.isApprox(previous_center, 0.0));

  point.point_w.z() = 0.875;
  for (const bool already_matched : {false, true}) {
    matched = already_matched;
    map.BuildSingleResidual(point, &root, 0, matched, probability, residual);
    EXPECT_EQ(matched, already_matched);
    EXPECT_DOUBLE_EQ(probability, 20.0);
    EXPECT_TRUE(point.normal.isApprox(previous_normal, 0.0));
    EXPECT_TRUE(residual.center_.isApprox(previous_center, 0.0));
  }
}

TEST(VoxelMapTest, ResidualListSkipsZeroScoresAfterPassingGate) {
  // With finite variance, a distance of 0.25 gives exp(-32768).
  constexpr double kSmallVariance = 1.0 / (1024.0 * 1024.0);
  struct ScoreCase {
    double variance;
    double gate;
  };
  const ScoreCase cases[] = {{kSmallVariance, 1024.0},
                             {std::numeric_limits<double>::infinity(), 3.0}};
  int next_plane_id = 0;
  VoxelOctreeNode primary(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(primary);
  VoxelOctreeNode neighbor(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(neighbor);
  neighbor.voxel_center_[0] = 1.5;
  neighbor.plane_ptr_->center_ = Eigen::Vector3d(1.5, 0.5, 0.5);
  neighbor.plane_ptr_->d_ = -0.5f;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
      {VOXEL_LOCATION(0, 0, 0), &primary},
      {VOXEL_LOCATION(1, 0, 0), &neighbor}};

  for (const int threads : {1, 2}) {
    SCOPED_TRACE(threads);
    for (const auto& test : cases) {
      SCOPED_TRACE(test.variance);
      VoxelMapOptions options;
      options.max_voxel_size_ = 1.0;
      options.sigma_num_ = test.gate;
      VoxelMapManager map(options, threads);
      map.voxel_map_ = voxels;
      std::vector<PointWithCovariance> points(2);
      auto& rejected = points[0];
      rejected.point_w = Eigen::Vector3d(0.875, 0.5, 0.5);
      rejected.point_b = rejected.point_w;
      rejected.var(2, 2) = test.variance;
      rejected.normal = Eigen::Vector3d::UnitX();
      auto& accepted = points[1];
      accepted.point_w = Eigen::Vector3d(0.5, 0.5, 0.25);
      accepted.point_b = accepted.point_w;
      accepted.var(2, 2) = 0.001;

      bool passed_gate = false;
      double score = 0.0;
      PointPlaneMatch direct_match{};
      map.BuildSingleResidual(rejected, &primary, 0, passed_gate, score,
                              direct_match);
      EXPECT_TRUE(passed_gate);
      EXPECT_EQ(score, 0.0);
      EXPECT_FALSE(direct_match.is_valid_);
      if (std::isfinite(test.variance)) {
        auto neighbor_point = rejected;
        map.BuildSingleResidual(neighbor_point, &neighbor, 0, passed_gate,
                                score, direct_match);
        EXPECT_GT(score, 0.0);
        EXPECT_TRUE(direct_match.is_valid_);
      }

      std::vector<PointPlaneMatch> residuals;
      map.BuildResidualListOMP(points, residuals);
      EXPECT_EQ(residuals.size(), 1u);
      if (residuals.size() == 1u) {
        EXPECT_TRUE(residuals.front().is_valid_);
        EXPECT_EQ(residuals.front().eigen_value_, 0.0);
        EXPECT_TRUE(residuals.front().point_w_.isApprox(accepted.point_w, 0.0));
      }
      EXPECT_TRUE(rejected.normal.isApprox(Eigen::Vector3d::UnitX(), 0.0));
    }
  }
}

TEST(VoxelMapTest, ResidualListKeepsEarlierMatchWhenLaterPlaneScoresZero) {
  for (const int threads : {1, 2}) {
    SCOPED_TRACE(threads);
    int next_plane_id = 0;
    VoxelOctreeNode root(1, 0, 3, 10, 0.01f, next_plane_id);
    for (const int index : {0, 7}) {
      root.leaves_[index] =
          new VoxelOctreeNode(1, 1, 3, 10, 0.01f, next_plane_id);
      InitializeTestPlane(*root.leaves_[index]);
    }
    auto& first_plane = *root.leaves_[0]->plane_ptr_;
    auto& last_plane = *root.leaves_[7]->plane_ptr_;
    last_plane.center_.z() = 0.5;
    last_plane.d_ = -0.5f;
    std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
        {VOXEL_LOCATION(0, 0, 0), &root}};
    VoxelMapOptions options;
    options.max_voxel_size_ = 1.0;
    options.max_layer_ = 1;
    options.sigma_num_ = 1024.0;
    VoxelMapManager map(options, threads);
    map.voxel_map_ = voxels;
    std::vector<PointWithCovariance> points(2);
    for (auto& point : points) {
      point.point_w = Eigen::Vector3d(0.5, 0.5, 0.25);
      point.point_b = point.point_w;
      point.var(2, 2) = 1.0 / (1024.0 * 1024.0);
    }

    std::vector<PointPlaneMatch> residuals;
    map.BuildResidualListOMP(points, residuals);
    ASSERT_EQ(residuals.size(), points.size());
    for (const auto& residual : residuals) {
      EXPECT_TRUE(residual.is_valid_);
      EXPECT_TRUE(residual.center_.isApprox(first_plane.center_, 0.0));
    }

    first_plane.center_ = last_plane.center_;
    first_plane.d_ = last_plane.d_;
    map.BuildResidualListOMP(points, residuals);
    EXPECT_TRUE(residuals.empty());
  }
}

TEST(VoxelMapTest, ResidualsUseNeighborAfterPrimaryRejection) {
  int next_plane_id = 0;
  VoxelOctreeNode primary(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(primary);
  primary.plane_ptr_->center_.z() = 0.0;
  primary.plane_ptr_->d_ = 0.0f;
  VoxelOctreeNode neighbor(0, 0, 3, 10, 0.01f, next_plane_id);
  InitializeTestPlane(neighbor);
  neighbor.voxel_center_[0] = 1.5;
  neighbor.plane_ptr_->center_.x() = 1.5;
  std::unordered_map<VOXEL_LOCATION, VoxelOctreeNode*> voxels{
      {VOXEL_LOCATION(0, 0, 0), &primary},
      {VOXEL_LOCATION(1, 0, 0), &neighbor}};
  VoxelMapOptions options;
  options.max_voxel_size_ = 1.0;
  for (const int threads : {1, 2}) {
    SCOPED_TRACE(threads);
    VoxelMapManager map(options, threads);
    map.voxel_map_ = voxels;
    std::vector<PointWithCovariance> points(3);
    for (std::size_t i = 0; i < points.size(); ++i) {
      points[i].point_w = Eigen::Vector3d(i == 1 ? 0.5 : 0.875, 0.5, 0.25);
      points[i].point_b = points[i].point_w;
      points[i].var = Eigen::Matrix3d::Identity() * 0.001;
    }
    std::vector<PointPlaneMatch> residuals;
    map.BuildResidualListOMP(points, residuals);
    ASSERT_EQ(residuals.size(), 2);
    for (const auto& residual : residuals) {
      EXPECT_DOUBLE_EQ(residual.point_w_.x(), 0.875);
      EXPECT_TRUE(residual.center_.isApprox(neighbor.plane_ptr_->center_, 0.0));
      EXPECT_FLOAT_EQ(residual.dis_to_plane_, 0.0f);
    }
    EXPECT_TRUE(points[1].normal.isZero(0.0));
  }
}

TEST(FrontendTest, OrdinaryCallerRunsRepeatedLidarOnlyWithoutPublisher) {
  EXPECT_TRUE(test_data::RunFrontendScenario(FrontendMode::kLidarOnly));
}

TEST(FrontendTest, OrdinaryCallerRunsRepeatedLidarInertialWithoutPublisher) {
  EXPECT_TRUE(test_data::RunFrontendScenario(FrontendMode::kLidarInertial));
}

TEST(FrontendTest, OrdinaryCallerRunsRepeatedTrackedVisualWithoutPublisher) {
  EXPECT_TRUE(
      test_data::RunFrontendScenario(FrontendMode::kLidarInertialVisual));
}

SynchronizedUpdate MakeScan(double time = 100.0,
                            UpdateKind kind = UpdateKind::kLidarOnly) {
  SynchronizedUpdate input;
  input.kind = kind;
  input.scan_start_time = time;
  input.timestamp = time + 0.125;
  PointCloud::Ptr cloud(new PointCloud);
  for (int i = 0; i < 2; ++i) {
    Point point{};
    point.x = 2 + i;
    point.intensity = 10;
    point.curvature = 125 * i;
    cloud->push_back(point);
  }
  input.cloud = cloud;
  if (kind == UpdateKind::kLidarInertial) {
    input.reference_time = time;
    for (double timestamp : {time + 0.0625, time + 0.125}) {
      input.imu.push_back(
          {timestamp, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, -9.81)});
    }
  }
  return input;
}

TEST(FrontendTest, WaitingDoesNotStartFirstFrame) {
  Frontend frontend(MakeOptions());
  EXPECT_FALSE(frontend.Process(SynchronizedUpdate{}).updated);
  EXPECT_DOUBLE_EQ(frontend.estimate_time(), -1.0);
  const auto result = frontend.Process(MakeScan());
  ASSERT_TRUE(result.updated);
  EXPECT_TRUE(result.first_frame);
}

TEST(FrontendTest, LidarOnlyUpdatesStateAndWorldCloud) {
  Frontend frontend(MakeOptions());
  auto input = MakeScan();
  const auto result = frontend.Process(input);
  ASSERT_TRUE(result.updated);
  EXPECT_EQ(result.kind, UpdateKind::kLidarOnly);
  EXPECT_DOUBLE_EQ(result.timestamp, 100.125);
  EXPECT_DOUBLE_EQ(result.relative_time, 101.125);
  const double duration = input.timestamp - input.scan_start_time;
  EXPECT_NEAR(result.prediction.cov(3, 7), FilterState().cov(7, 7) * duration,
              1e-15);
  EXPECT_TRUE(result.estimate.cov.isApprox(frontend.state().cov, 0));
  ASSERT_TRUE(result.world_cloud);
  ASSERT_EQ(result.world_cloud->size(), 2);
  EXPECT_FLOAT_EQ(result.world_cloud->front().x, 2);
  EXPECT_FLOAT_EQ(result.world_cloud->back().x, 3);
}

TEST(FrontendTest, ContinuousScansKeepSharedStateAndMap) {
  Frontend frontend(MakeOptions());
  auto input = MakeScan();
  ASSERT_TRUE(frontend.Process(input).updated);
  input = MakeScan(100.25);
  const auto result = frontend.Process(input);
  ASSERT_TRUE(result.updated);
  EXPECT_FALSE(result.first_frame);
  EXPECT_DOUBLE_EQ(result.timestamp, 100.375);
  EXPECT_DOUBLE_EQ(result.relative_time, 101.375);
  EXPECT_TRUE(result.estimate.cov.isApprox(frontend.state().cov, 0));
  ASSERT_EQ(result.world_cloud->size(), 2);
  EXPECT_FLOAT_EQ(result.world_cloud->front().x, 2);
}

TEST(FrontendTest, ResultStateSnapshotSurvivesNextUpdate) {
  Frontend frontend(MakeOptions());
  auto input = MakeScan();
  const auto first = frontend.Process(input);
  ASSERT_TRUE(first.updated);
  const double position_velocity_covariance =
      FilterState().cov(7, 7) * (input.timestamp - input.scan_start_time);
  input = MakeScan(100.25);
  ASSERT_TRUE(frontend.Process(input).updated);
  EXPECT_NEAR(first.prediction.cov(3, 7), position_velocity_covariance, 1e-15);
  EXPECT_NEAR(first.estimate.cov(3, 7), position_velocity_covariance, 1e-15);
  EXPECT_GT(frontend.state().cov(3, 7), first.estimate.cov(3, 7));
}

TEST(FrontendTest, InstancesDoNotShareState) {
  Frontend first(MakeOptions());
  Frontend second(MakeOptions());
  auto input = MakeScan();
  ASSERT_TRUE(first.Process(input).updated);
  EXPECT_DOUBLE_EQ(second.state().cov(3, 7), 0);
  EXPECT_NE(&first.state(), &second.state());
  input = MakeScan(200.0);
  const auto result = second.Process(input);
  ASSERT_TRUE(result.updated);
  EXPECT_TRUE(result.first_frame);
  EXPECT_DOUBLE_EQ(result.timestamp, 200.125);
}

TEST(FrontendTest, InitialImuReturnsPredictionWithoutMapping) {
  auto options = MakeOptions();
  options.imu.enabled = true;
  Frontend frontend(options);
  auto input = MakeScan(100, UpdateKind::kLidarInertial);
  const auto result = frontend.Process(input);
  EXPECT_FALSE(result.updated);
  EXPECT_TRUE(result.first_frame);
  EXPECT_TRUE(result.prediction.gravity.isApprox(Eigen::Vector3d(0, 0, 9.81)));
  EXPECT_FALSE(result.updated);
  EXPECT_FALSE(result.world_cloud);
  EXPECT_TRUE(frontend.imu_needs_initialization());
  EXPECT_DOUBLE_EQ(frontend.imu_mean_acceleration_norm(), 0);
}

TEST(FrontendTest, AdvancesItsEstimateTimeAfterImuInitialization) {
  auto options = MakeOptions();
  options.imu.enabled = true;
  options.imu.initialization_samples = 1;
  Frontend frontend(options);
  EXPECT_DOUBLE_EQ(frontend.estimate_time(), -1.0);

  const auto first = MakeScan(100.0, UpdateKind::kLidarInertial);
  const auto initialized = frontend.Process(first);
  EXPECT_TRUE(initialized.imu_initialized);
  EXPECT_FALSE(initialized.updated);
  EXPECT_DOUBLE_EQ(initialized.timestamp, 100.125);
  EXPECT_DOUBLE_EQ(frontend.estimate_time(), 100.125);

  auto next = MakeScan(100.125, UpdateKind::kLidarInertial);
  next.reference_time = frontend.estimate_time();
  const auto lidar = frontend.Process(next);
  ASSERT_TRUE(lidar.updated);
  EXPECT_DOUBLE_EQ(frontend.estimate_time(), 100.25);
  EXPECT_DOUBLE_EQ(lidar.timestamp, 100.25);

  SynchronizedUpdate image;
  image.kind = UpdateKind::kVisual;
  image.timestamp = image.reference_time = frontend.estimate_time();
  image.image = cv::Mat(512, 512, CV_8UC3, cv::Scalar(41, 53, 67));
  const auto visual = frontend.Process(image);
  ASSERT_TRUE(visual.updated);
  EXPECT_EQ(image.image.type(), CV_8UC3);
  EXPECT_EQ(image.image.at<cv::Vec3b>(0, 0), cv::Vec3b(41, 53, 67));
  EXPECT_DOUBLE_EQ(frontend.estimate_time(), 100.25);
}

TEST(ImuProcessorTest, InitializesBothBiasNoiseCoefficientsToFrontendDefaults) {
  const ImuProcessor processor;
  EXPECT_TRUE(processor.cov_bias_gyr.isConstant(0.0001));
  EXPECT_TRUE(processor.cov_bias_acc.isConstant(0.0001));
}

TEST(FrontendTest, PredictsBiasCovariancesWithAndWithoutBiasEstimation) {
  for (const bool estimate_bias : {true, false}) {
    SCOPED_TRACE(estimate_bias);
    auto options = MakeOptions();
    auto& imu = options.imu;
    imu.enabled = true;
    imu.estimate_bias = estimate_bias;
    imu.initialization_samples = 1;
    imu.gyroscope_bias_covariance = 0.25;
    imu.accelerometer_bias_covariance = 0.5;
    Frontend frontend(options);
    auto input = MakeScan(100, UpdateKind::kLidarInertial);
    const auto initial = frontend.Process(input);
    ASSERT_TRUE(initial.imu_initialized);
    input = MakeScan(100.125, UpdateKind::kLidarInertial);
    const auto predicted = frontend.Process(input).prediction.cov;

    // The second scan spans two IMU intervals, each 1/16 second.
    constexpr double kSumSquaredDt = 2 * 0.0625 * 0.0625;
    for (int axis = 0; axis < 3; ++axis) {
      const int gyro_bias = 10 + axis;
      const int accel_bias = 13 + axis;
      EXPECT_DOUBLE_EQ(predicted(gyro_bias, gyro_bias),
                       initial.prediction.cov(gyro_bias, gyro_bias) +
                           imu.gyroscope_bias_covariance * kSumSquaredDt);
      EXPECT_DOUBLE_EQ(predicted(accel_bias, accel_bias),
                       initial.prediction.cov(accel_bias, accel_bias) +
                           imu.accelerometer_bias_covariance * kSumSquaredDt);
      EXPECT_EQ(predicted(axis, gyro_bias) != 0, estimate_bias);
      EXPECT_EQ(predicted(7 + axis, accel_bias) != 0, estimate_bias);
    }
  }
}

TEST(FrontendTest, EmptyVisualInputDoesNotUpdate) {
  auto options = MakeOptions();
  options.imu.enabled = true;
  Frontend frontend(options);
  auto input = MakeScan(100, UpdateKind::kLidarInertial);
  frontend.Process(input);
  SynchronizedUpdate visual;
  visual.kind = UpdateKind::kVisual;
  visual.timestamp = 100.125;
  visual.reference_time = frontend.estimate_time();
  const auto result = frontend.Process(visual);
  EXPECT_FALSE(result.updated);
  EXPECT_FALSE(result.first_frame);
  EXPECT_EQ(result.kind, UpdateKind::kVisual);
}

TEST(FrontendTest, DiagnosticOutputsResetForSkippedAndOtherUpdateKinds) {
  auto options = MakeOptions();
  options.imu.enabled = false;
  Frontend frontend(options);
  LioTiming lio;
  lio.imu_deskew_seconds = 7;
  lio.map_build_seconds = 7;
  VioTiming vio{7, 7, 7, 7, 7, 7};
  const auto expect_empty_visual = [&] {
    EXPECT_EQ(vio.imu_seconds, 0);
    EXPECT_EQ(vio.image_preparation_seconds, 0);
    EXPECT_EQ(vio.map_retrieval_seconds, 0);
    EXPECT_EQ(vio.state_estimation_seconds, 0);
    EXPECT_EQ(vio.map_update_seconds, 0);
    EXPECT_EQ(vio.visualization_seconds, 0);
  };
  SynchronizedUpdate waiting;
  EXPECT_FALSE(frontend.Process(waiting, &lio, &vio).updated);
  expect_empty_visual();
  EXPECT_EQ(lio.imu_deskew_seconds, 0);
  EXPECT_FALSE(lio.map_build_seconds.has_value());

  auto visual_options = MakeOptions();
  visual_options.imu.enabled = true;
  Frontend visual_frontend(visual_options);
  SynchronizedUpdate visual;
  visual.kind = UpdateKind::kVisual;
  visual.reference_time = 100;
  visual.timestamp = 100.125;
  vio = {7, 7, 7, 7, 7, 7};
  EXPECT_FALSE(visual_frontend.Process(visual, &lio, &vio).updated);
  expect_empty_visual();
  EXPECT_EQ(lio.imu_deskew_seconds, 0);

  auto input = MakeScan();
  vio = {7, 7, 7, 7, 7, 7};
  EXPECT_TRUE(frontend.Process(input, &lio, &vio).updated);
  expect_empty_visual();
  EXPECT_TRUE(lio.map_build_seconds.has_value());
}

TEST(FrontendTest, ImuDiagnosticsExposeOriginalUncorrectedMeans) {
  auto options = MakeOptions();
  options.imu.enabled = true;
  options.imu.initialization_samples = 1;
  Frontend frontend(options);
  auto input = MakeScan(100, UpdateKind::kLidarInertial);
  const auto initialized = frontend.Process(input);
  EXPECT_TRUE(initialized.imu_initialized);
  EXPECT_TRUE(initialized.imu_diagnostics.empty());
  input = MakeScan(100.25, UpdateKind::kLidarInertial);
  const auto result = frontend.Process(input);
  ASSERT_EQ(result.imu_diagnostics.size(), 2);
  EXPECT_DOUBLE_EQ(result.imu_diagnostics[0].relative_time, 0.125);
  EXPECT_DOUBLE_EQ(result.imu_diagnostics[1].relative_time, 0.3125);
  for (const auto& diagnostic : result.imu_diagnostics) {
    EXPECT_TRUE(diagnostic.angular_velocity.isZero(0));
    EXPECT_TRUE(
        diagnostic.acceleration.isApprox(Eigen::Vector3d(0, 0, -9.81), 0));
  }
}

TEST(FrontendTest, OptionalMapSnapshotsExposePlanesAndEffectivePoints) {
  auto options = MakeOptions();
  options.output_effective_points = true;
  options.voxel_map.is_pub_plane_map_ = true;
  options.voxel_map.max_voxel_size_ = 10;
  Frontend frontend(options);
  auto input = MakeScan();
  PointCloud::Ptr cloud(new PointCloud);
  for (float x : {1, 2, 3}) {
    for (float y : {1, 2, 3}) {
      Point point;
      point.x = x;
      point.y = y;
      point.z = 0;
      point.curvature = 125;
      cloud->push_back(point);
    }
  }
  input.cloud = cloud;
  const auto result = frontend.Process(input);
  ASSERT_TRUE(result.updated);
  ASSERT_TRUE(result.effective_cloud);
  EXPECT_TRUE(result.has_plane_visualization);
  ASSERT_FALSE(result.planes.empty());
  EXPECT_TRUE(result.planes.front().valid);
  EXPECT_NEAR(result.planes.front().center.x(), 2, 1e-6);
  // Nine initial points plus the first six insertions trigger the old map's
  // refresh: (9 * 2 + 3 * 1 + 3 * 2) / 15 = 1.8. The last three wait.
  EXPECT_NEAR(result.planes.front().center.y(), 1.8, 1e-6);
  EXPECT_NEAR(result.planes.front().normal.norm(), 1, 1e-12);
}

TEST(FrontendTest, ExtrinsicsTransformOutputCloud) {
  auto options = MakeOptions();
  options.calibration.imu_from_lidar.rotation << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  options.calibration.imu_from_lidar.translation << 1, 2, 3;
  Frontend frontend(options);
  auto input = MakeScan();
  const auto result = frontend.Process(input);
  ASSERT_TRUE(result.updated);
  ASSERT_EQ(result.world_cloud->size(), 2);
  EXPECT_FLOAT_EQ(result.world_cloud->front().x, 1);
  EXPECT_FLOAT_EQ(result.world_cloud->front().y, 4);
  EXPECT_FLOAT_EQ(result.world_cloud->front().z, 3);
  EXPECT_FLOAT_EQ(result.world_cloud->back().y, 5);
}

}  // namespace
}  // namespace livo_atlas
