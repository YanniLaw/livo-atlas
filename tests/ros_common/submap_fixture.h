#ifndef LIVO_ATLAS_TESTS_ROS_COMMON_SUBMAP_FIXTURE_H_
#define LIVO_ATLAS_TESTS_ROS_COMMON_SUBMAP_FIXTURE_H_

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>
#include <utility>
#include <vector>

#include "core/fixtures.h"
#include "livo_atlas/core/map_view.h"
#include "livo_atlas/io/keyframe_store.h"
#include "livo_atlas/mapping/keyframe.h"

namespace livo_atlas::test {

class SubmapFixture : public testing::Test {
 protected:
  void TearDown() override {
    std::filesystem::remove_all(options_.exporter.directory);
  }

  void AppendFrame() {
    const auto id = submaps_.size();
    PointCloud::Ptr cloud(new PointCloud);
    Point point{};
    point.x = 1;
    point.y = 2;
    point.z = 3;
    point.intensity = 4;
    cloud->push_back(point);
    Keyframe frame;
    frame.id = id;
    frame.timestamp = frame.cloud_timestamp = 10 + id;
    frame.odom_from_body.translation.x() = 2 + id;
    frame.cloud = cloud;
    frames_.Append(frame);
    poses_.poses.push_back({id, frame.odom_from_body});
    ++poses_.frame_count;
    submaps_.push_back({{id, id, {id}}, {}, 2, OnlineSubmapState::kSealed});
  }

  std::shared_ptr<const MapView> Capture(double correction = 0) const {
    auto poses = poses_;
    if (correction != 0) {
      poses.version = 1;
      poses.optimized_frame_count = poses.frame_count;
      poses.parent_frame = PoseFrame::kMap;
      for (auto& pose : poses.poses) {
        pose.map_from_body.translation.x() += correction;
      }
    }
    return std::make_shared<const MapView>(
        MapView{frames_.calibration(), frames_.CaptureReadView(), submaps_,
                std::make_shared<const PoseSnapshot>(std::move(poses))});
  }

 private:
  const SystemOptions options_ = Options(FrontendMode::kLidarOnly);
  KeyframeStore frames_{options_.exporter.directory,
                        options_.frontend.calibration};
  PoseSnapshot poses_;
  std::vector<OnlineSubmap> submaps_;
};

}  // namespace livo_atlas::test

#endif  // LIVO_ATLAS_TESTS_ROS_COMMON_SUBMAP_FIXTURE_H_
