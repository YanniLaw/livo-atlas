#include "livo_atlas/core/livo_system.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "core/fixtures.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/frontend/imu/imu_propagation.h"
#include "test_images.h"
namespace livo_atlas {
namespace {

TEST(SystemOptionsTest, DerivesModesFromSensorFlags) {
  EXPECT_EQ(SystemOptions().frontend_mode(), FrontendMode::kLidarOnly);
  for (const auto mode : {FrontendMode::kLidarOnly, FrontendMode::kLidarInertial,
                          FrontendMode::kLidarInertialVisual}) {
    const auto options = PrepareSystemOptions(test::Options(mode));
    EXPECT_EQ(options.frontend_mode(), mode);
    EXPECT_EQ(options.exporter.mode, mode);
    EXPECT_EQ(options.colorizer.mode, mode);
  }
}

TEST(SystemTest, StageTimingTracksAdmittedQueuesAndReadySteps) {
  FlushStageTimings();
  for (bool enabled : {false, true}) {
    SCOPED_TRACE(enabled);
    auto options = test::Options(FrontendMode::kLidarOnly);
    options.stage_timing = enabled;
    options.frontend.voxel_map.max_iterations_ = 1;
    LivoSystem system(options);
    testing::internal::CaptureStderr();
    EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
    EXPECT_TRUE(system.AddLidar(test::Scan(100)));
    EXPECT_TRUE(system.AddLidar(test::Scan(100.25)));
    EXPECT_EQ(system.Update({}), SyncStatus::kReady);
    EXPECT_EQ(system.Update({}), SyncStatus::kReady);
    for (int step = 0; step < 10; ++step) {
      EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
    }
    system.Finish();
    const auto before_flush = testing::internal::GetCapturedStderr();
    EXPECT_EQ(before_flush.find("livo_atlas timing stage="), std::string::npos);
    EXPECT_EQ(before_flush.find("livo_atlas lio_estimation iterations="),
              std::string::npos);
    testing::internal::CaptureStderr();
    FlushStageTimings();
    const auto log = before_flush + testing::internal::GetCapturedStderr();
    const std::string sync = "livo_atlas timing stage=synchronization seconds=";
    if (enabled) {
      const auto first = log.find(sync);
      ASSERT_NE(first, std::string::npos);
      const auto second = log.find(sync, first + sync.size());
      ASSERT_NE(second, std::string::npos);
      EXPECT_EQ(log.find(sync, second + sync.size()), std::string::npos);
      EXPECT_NE(log.find("livo_atlas timing stage=lidar_preprocess seconds="),
                std::string::npos);
      EXPECT_NE(log.find("livo_atlas timing stage=frontend_process seconds="),
                std::string::npos);
      for (const char* stage : {"imu_deskew", "cloud_preparation",
                                "state_estimation", "map_update",
                                "estimation_setup", "residual_preparation",
                                "residual_search", "jacobian", "ekf_update"}) {
        const std::string metric = "livo_atlas timing stage=lio_";
        const auto initial = metric + "first_" + stage + " seconds=";
        const auto regular = metric + stage + " seconds=";
        const auto first_update = log.find(initial);
        const auto next_update = log.find(regular);
        ASSERT_NE(first_update, std::string::npos) << initial;
        ASSERT_NE(next_update, std::string::npos) << regular;
        EXPECT_LT(first_update, next_update);
        EXPECT_EQ(log.find(initial, first_update + initial.size()),
                  std::string::npos);
        EXPECT_EQ(log.find(regular, next_update + regular.size()),
                  std::string::npos);
      }
      const std::string build = "livo_atlas timing stage=lio_map_build seconds=";
      const auto build_start = log.find(build);
      ASSERT_NE(build_start, std::string::npos);
      EXPECT_EQ(log.find(build, build_start + build.size()), std::string::npos);
      const std::string iterations = "livo_atlas lio_estimation iterations=1";
      const auto first_count = log.find(iterations);
      ASSERT_NE(first_count, std::string::npos);
      const auto second_count =
          log.find(iterations, first_count + iterations.size());
      ASSERT_NE(second_count, std::string::npos);
      EXPECT_EQ(log.find(iterations, second_count + iterations.size()),
                std::string::npos);
      EXPECT_NE(log.find("sensor_buffer_peak queue=lidar count=2 span_s=0.25"),
                std::string::npos);
    } else {
      EXPECT_EQ(log.find("livo_atlas timing stage="), std::string::npos);
      EXPECT_EQ(log.find("livo_atlas lio_estimation iterations="),
                std::string::npos);
      EXPECT_EQ(log.find("sensor_buffer_peak"), std::string::npos);
    }
  }
}

TEST(SystemTest, VisualStagesBelongToSuccessfulVisualUpdates) {
  FlushStageTimings();
  for (bool enabled : {false, true}) {
    SCOPED_TRACE(enabled);
    auto options = test::Options(FrontendMode::kLidarInertialVisual);
    options.stage_timing = enabled;
    LivoSystem system(options);
    int visual_updates = 0;
    for (int frame = 0; frame < 6; ++frame) {
      const double timestamp = 100 + frame * 0.25;
      ASSERT_TRUE(system.AddLidar(test::Scan(timestamp)));
      for (double offset : {0.0625, 0.125, 0.1875}) {
        ASSERT_TRUE(system.AddImu(
            {timestamp + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
      }
      ASSERT_TRUE(system.AddImage(
          {timestamp + 0.125, test_data::MakeImage(512, 512, 3)}));
      system.ProcessAvailable([&](const auto& result, const auto&, double) {
        if (result.kind == UpdateKind::kVisual) ++visual_updates;
      });
    }
    ASSERT_GT(visual_updates, 0);
    system.Finish();
    testing::internal::CaptureStderr();
    FlushStageTimings();
    const auto log = testing::internal::GetCapturedStderr();
    if (!enabled) {
      EXPECT_EQ(log.find("livo_atlas timing stage="), std::string::npos);
      continue;
    }
    const std::array<std::string, 6> stages = {
        "imu", "image_preparation", "map_retrieval", "state_estimation",
        "map_update", "visualization"};
    std::vector<std::string> expected_updates;
    for (const auto& stage : stages) {
      const std::regex pattern(
          "stage=vio_" + stage +
          " seconds=([^ ]+) time_ns=[0-9]+ sequence=[0-9]+ "
          "update_id=([1-9][0-9]*) kind=vio");
      std::vector<std::string> updates;
      for (std::sregex_iterator it(log.begin(), log.end(), pattern), end;
           it != end; ++it) {
        const double seconds = std::stod((*it)[1]);
        EXPECT_TRUE(std::isfinite(seconds));
        EXPECT_GE(seconds, 0);
        updates.push_back((*it)[2]);
      }
      EXPECT_EQ(updates.size(), static_cast<std::size_t>(visual_updates))
          << stage;
      if (stage == stages.front()) expected_updates = updates;
      EXPECT_EQ(updates, expected_updates) << stage;
    }
    EXPECT_EQ(std::adjacent_find(expected_updates.begin(),
                                expected_updates.end()),
              expected_updates.end());
  }
}

TEST(SystemTest, FinishingOneSystemDoesNotFlushAnotherSystemsTimings) {
  FlushStageTimings();
  auto first_options = test::Options(FrontendMode::kLidarOnly);
  first_options.stage_timing = true;
  auto second_options = test::Options(FrontendMode::kLidarOnly);
  second_options.stage_timing = true;
  LivoSystem first(first_options);
  LivoSystem second(second_options);

  testing::internal::CaptureStderr();
  EXPECT_TRUE(first.AddLidar(test::Scan(100)));
  EXPECT_EQ(first.Update([](const auto&, const auto&, double) {
              LogStageSeconds("first_system_callback", 0.01);
            }),
            SyncStatus::kReady);
  first.Finish();
  const auto first_log = testing::internal::GetCapturedStderr();
  EXPECT_EQ(first_log.find("livo_atlas timing stage="), std::string::npos);

  testing::internal::CaptureStderr();
  EXPECT_TRUE(second.AddLidar(test::Scan(101)));
  EXPECT_EQ(second.Update([](const auto&, const auto&, double) {
              LogStageSeconds("second_system_callback", 0.02);
            }),
            SyncStatus::kReady);
  second.Finish();
  second.Finish();
  const auto second_log = testing::internal::GetCapturedStderr();
  EXPECT_EQ(second_log.find("livo_atlas timing stage="), std::string::npos);

  testing::internal::CaptureStderr();
  FlushStageTimings();
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("stage=first_system_callback seconds="),
            std::string::npos);
  EXPECT_NE(log.find("stage=second_system_callback seconds="),
            std::string::npos);
  testing::internal::CaptureStderr();
  FlushStageTimings();
  EXPECT_TRUE(testing::internal::GetCapturedStderr().empty());
}

TEST(SystemTest, UpdatedCallbackAndFrontendTimingsShareUpdateContext) {
  FlushStageTimings();
  auto options = test::Options(FrontendMode::kLidarOnly);
  options.stage_timing = true;
  LivoSystem system(options);
  EXPECT_TRUE(system.AddLidar(test::Scan(100)));
  EXPECT_EQ(system.Update([](const auto&, const auto&, double) {
              LogStageSeconds("owner_callback", 0.01);
            }),
            SyncStatus::kReady);
  LogStageSeconds("outside_update", 0.02);
  system.Finish();

  testing::internal::CaptureStderr();
  FlushStageTimings();
  const auto log = testing::internal::GetCapturedStderr();
  const auto line_for = [&](const char* prefix) {
    const auto begin = log.find(prefix);
    EXPECT_NE(begin, std::string::npos) << prefix;
    if (begin == std::string::npos) return std::string{};
    return log.substr(begin, log.find('\n', begin) - begin);
  };
  const auto callback = line_for("stage=owner_callback seconds=");
  std::smatch match;
  ASSERT_TRUE(std::regex_search(
      callback, match, std::regex(" update_id=([1-9][0-9]*) kind=lio")));
  const auto context = " update_id=" + match[1].str() + " kind=lio";
  for (const char* prefix : {"stage=synchronization seconds=",
                             "stage=frontend_process seconds=",
                             "stage=lio_first_state_estimation seconds=",
                             "livo_atlas lio_estimation iterations="}) {
    EXPECT_NE(line_for(prefix).find(context), std::string::npos) << prefix;
  }
  EXPECT_NE(line_for("stage=outside_update seconds=")
                .find(" update_id=0 kind=none"),
            std::string::npos);
}

TEST(SystemTest, FailedCallbackKeepsTimingsBufferedUntilAfterDestruction) {
  FlushStageTimings();
  auto options = test::Options(FrontendMode::kLidarOnly);
  options.stage_timing = true;
  testing::internal::CaptureStderr();
  {
    LivoSystem system(options);
    EXPECT_TRUE(system.AddLidar(test::Scan(100)));
    EXPECT_THROW(system.Update([](const auto&, const auto&, double) {
                   LogStageSeconds("failed_callback", 0.01);
                   throw std::runtime_error("Owner callback failed");
                 }),
                 std::runtime_error);
  }
  const auto before_flush = testing::internal::GetCapturedStderr();
  EXPECT_EQ(before_flush.find("livo_atlas timing stage="), std::string::npos);
  LogStageSeconds("after_failed_callback", 0.02);
  testing::internal::CaptureStderr();
  FlushStageTimings();
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_TRUE(std::regex_search(
      log, std::regex("stage=failed_callback[^\\n]* update_id=[1-9][0-9]* "
                      "kind=lio")));
  EXPECT_TRUE(std::regex_search(
      log, std::regex("stage=after_failed_callback[^\\n]* update_id=0 "
                      "kind=none")));
}

TEST(SystemTest, StageTimingTracksStartupPeaksBeforeLidarAnchor) {
  FlushStageTimings();
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.stage_timing = true;
  LivoSystem system(options);
  testing::internal::CaptureStderr();
  for (double timestamp : {100.0, 104.5, 102.0}) {
    EXPECT_TRUE(system.AddImu(
        {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  }
  const auto image = test_data::MakeImage(512, 512, 3);
  EXPECT_TRUE(system.AddImage({100, image}));
  EXPECT_TRUE(system.AddImage({105, image}));
  EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
  system.Finish();
  FlushStageTimings();
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_NE(log.find("sensor_buffer_peak queue=startup_imu count=3 span_s=4.5"),
            std::string::npos);
  EXPECT_NE(log.find("sensor_buffer_peak queue=startup_image count=2 span_s=5"),
            std::string::npos);
  EXPECT_NE(log.find("sensor_buffer_peak queue=imu count=0"),
            std::string::npos);
}

TEST(SystemOptionsTest, RejectsInvalidDirectOptionsBeforeTouchingOutput) {
  const std::array<std::function<void(SystemOptions&)>, 18> corrupt = {
      [](auto& options) {
        options.frontend.imu.gyroscope_bias_covariance =
            std::numeric_limits<double>::quiet_NaN();
      },
      [](auto& options) {
        options.frontend.imu.accelerometer_bias_covariance =
            std::numeric_limits<double>::infinity();
      },
      [](auto& options) { options.frontend.openmp_threads = 0; },
      [](auto& options) { options.frontend.openmp_threads = -1; },
      [](auto& options) { options.lidar_enabled = false; },
      [](auto& options) {
        options.image_enabled = true;
        options.frontend.imu.enabled = false;
      },
      [](auto& options) { options.sensor_buffer.max_lidar_scans = 0; },
      [](auto& options) { options.sensor_buffer.max_imu_samples = -1; },
      [](auto& options) { options.sensor_buffer.max_images = 0; },
      [](auto& options) { options.sensor_buffer.max_span_s = 0; },
      [](auto& options) {
        options.sensor_buffer.max_span_s =
            std::numeric_limits<double>::quiet_NaN();
      },
      [](auto& options) {
        options.frontend.calibration.imu_from_lidar.translation.x() =
            std::numeric_limits<double>::quiet_NaN();
      },
      [](auto& options) {
        options.frontend.calibration.imu_from_lidar.rotation(0, 0) = 2;
      },
      [](auto& options) {
        options.frontend.calibration.camera_from_lidar.translation.y() =
            std::numeric_limits<double>::infinity();
      },
      [](auto& options) {
        options.frontend.calibration.camera_from_lidar.rotation(0, 0) = -1;
      },
      [](auto& options) {
        options.frontend.visual.outlier_threshold =
            std::numeric_limits<double>::quiet_NaN();
      },
      [](auto& options) {
        options.frontend.visual.plot_time =
            std::numeric_limits<double>::infinity();
      },
      [](auto& options) {
        options.colorizer.minimum_color_distance =
            std::numeric_limits<double>::quiet_NaN();
      }};
  for (bool existing : {false, true}) {
    for (std::size_t index = 0; index < corrupt.size(); ++index) {
      SCOPED_TRACE(index);
      SCOPED_TRACE(existing);
      auto options = test::Options(FrontendMode::kLidarOnly);
      const auto directory = options.exporter.directory;
      if (existing) {
        std::filesystem::create_directories(directory);
        for (const char* name : {"mat_pre.txt", "mat_out.txt"})
          std::ofstream(directory / name) << "keep existing data";
      }
      corrupt[index](options);
      EXPECT_THROW(PrepareSystemOptions(options), std::invalid_argument);
      EXPECT_THROW((void)LivoSystem(options), std::invalid_argument);
      if (existing) {
        for (const char* name : {"mat_pre.txt", "mat_out.txt"}) {
          std::ifstream input(directory / name);
          std::string content;
          std::getline(input, content);
          EXPECT_EQ(content, "keep existing data");
        }
      } else {
        EXPECT_FALSE(std::filesystem::exists(directory));
      }
    }
  }
}

TEST(SystemTest, StalledImageBufferFailsAfterDefaultCapacity) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  const auto image = test_data::MakeImage(512, 512, 3);
  EXPECT_EQ(options.sensor_buffer.max_images, 32);
  for (const int limit : {32, 2}) {
    SCOPED_TRACE(limit);
    options.sensor_buffer.max_images = limit;
    options.exporter.directory /= std::to_string(limit);
    LivoSystem system(options);
    ASSERT_TRUE(system.AddLidar(test::Scan(100)));
    for (int i = 0; i < limit; ++i) {
      ASSERT_TRUE(system.AddImage({100 + i * .0625, image}));
      EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
    }
    EXPECT_THROW(system.AddImage({100 + limit * .0625, image}),
                 std::overflow_error);
    EXPECT_THROW(system.Update({}), std::overflow_error);
    EXPECT_THROW(system.Finish(), std::overflow_error);
    EXPECT_FALSE(system.IsFinished());
  }
}

TEST(SystemTest, StalledImuBufferAcceptsExactDefaultSpanThenFails) {
  LivoSystem system(test::Options(FrontendMode::kLidarInertialVisual));
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  for (double timestamp : {100.0, 103.0}) {
    ASSERT_TRUE(system.AddImu(
        {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
  }
  EXPECT_THROW(
      system.AddImu({103.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}),
      std::overflow_error);
}

TEST(SystemTest, StalledImuBufferChecksLimitsAfterDriverCorrection) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.sensor_buffer.max_imu_samples = 2;
  options.sensor_buffer.max_span_s = .25;
  options.driver_fix = true;
  LivoSystem system(options);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  for (double timestamp : {90.0, 100.25}) {
    ASSERT_TRUE(system.AddImu(
        {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
  }
  EXPECT_THROW(system.AddImu(
                   {100.25, Eigen::Vector3d::Zero(), {0, 0, -9.81}}),
               std::overflow_error);
}

TEST(SystemTest, LidarRollbackLeavesCapacityAndValidScansIntact) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.sensor_buffer.max_lidar_scans = 2;
  options.sensor_buffer.max_span_s = .5;
  LivoSystem system(options);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  ASSERT_TRUE(system.AddLidar(test::Scan(100.5)));
  EXPECT_FALSE(system.AddLidar({98, {}}));
  LivoxPoint point;
  point.z = 4;
  EXPECT_FALSE(system.AddLidar({98, std::vector<LivoxPoint>{point}}));
  EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
  EXPECT_FALSE(system.AddLidar(test::Scan(99)));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 2u);
  EXPECT_EQ(system.GetSlamStatus().lidar_rollback_rejections, 1u);
  EXPECT_THROW(system.AddLidar(test::Scan(100.75)), std::overflow_error);
}

void CheckNonfiniteTimestamps(bool image, bool hilti) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.hilti = hilti;
  LivoSystem reference(options);
  options.exporter.directory /= "injected";
  LivoSystem injected(options);
  const auto pixels = test_data::MakeImage(512, 512, 3);
  std::array<std::vector<FilterState>, 2> states;
  std::array<std::vector<double>, 2> times;
  for (int frame = 0; frame < (hilti ? 16 : 6); ++frame) {
    const double timestamp = 100 + frame * .25;
    if (!image) {
      for (double bad : {std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        ASSERT_FALSE(injected.AddLidar(test::Scan(bad)));
      }
    }
    for (auto* session : {&reference, &injected}) {
      ASSERT_TRUE(session->AddLidar(test::Scan(timestamp)));
      for (double offset : {.0625, .125, .1875}) {
        ASSERT_TRUE(session->AddImu(
            {timestamp + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
      }
    }
    if (image) {
      for (double bad : {std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        ASSERT_FALSE(injected.AddImage({bad, pixels}));
      }
    }
    const bool accepted = reference.AddImage({timestamp + .125, pixels});
    ASSERT_EQ(injected.AddImage({timestamp + .125, pixels}), accepted);
    std::array<LivoSystem*, 2> sessions = {&reference, &injected};
    for (std::size_t index = 0; index < sessions.size(); ++index) {
      sessions[index]->ProcessAvailable(
          [&](const auto& result, const auto&, double) {
            EXPECT_TRUE(result.estimate.pos_end.allFinite());
            EXPECT_TRUE(result.estimate.cov.allFinite());
            states[index].push_back(result.estimate);
            times[index].push_back(result.timestamp);
          });
    }
  }
  ASSERT_GT(states[0].size(), 2u);
  ASSERT_EQ(states[0].size(), states[1].size());
  EXPECT_EQ(times[0], times[1]);
  for (std::size_t index = 0; index < states[0].size(); ++index) {
    EXPECT_TRUE(states[0][index].pos_end == states[1][index].pos_end);
    EXPECT_TRUE(states[0][index].cov == states[1][index].cov);
  }
  reference.Finish();
  injected.Finish();
}

TEST(SystemTest, NonfiniteLidarTimesCannotChangeSubsequentValidEstimates) {
  CheckNonfiniteTimestamps(false, false);
}

TEST(SystemTest, NonfiniteImageTimesCannotBlockEstimatesOrAdvanceHiltiPhase) {
  CheckNonfiniteTimestamps(true, false);
  CheckNonfiniteTimestamps(true, true);
}

TEST(SystemStepTest, LidarOnlyStepPreservesAnchorAndProducesFiniteWorldCloud) {
  LivoSystem session(test::Options(FrontendMode::kLidarOnly));
  int updates = 0;
  for (int frame = 0; frame < 2; ++frame) {
    const double timestamp = 100 + frame * .25;
    ASSERT_TRUE(session.AddLidar(test::Scan(timestamp)));
    EXPECT_EQ(session.Update([&](const auto& result, const auto&, double) {
      ++updates;
      EXPECT_DOUBLE_EQ(result.timestamp, timestamp + .125);
      EXPECT_DOUBLE_EQ(result.timestamp - result.relative_time, 100);
      ASSERT_TRUE(result.world_cloud);
      EXPECT_FALSE(result.world_cloud->empty());
      EXPECT_TRUE(result.estimate.pos_end.allFinite());
    }),
              SyncStatus::kReady);
  }
  EXPECT_EQ(updates, 2);
  EXPECT_EQ(session.Update({}), SyncStatus::kWaiting);
  session.Finish();
}

TEST(SystemStepTest, CoverageUsesTimeBeforeSecondNanosecondQuantization) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.driver_fix = true;
  LivoSystem session(options);
  ASSERT_TRUE(session.AddLidar(test::Scan(.975)));
  ASSERT_TRUE(session.AddImu({100.1, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_EQ(session.Update({}), SyncStatus::kWaiting);
  ASSERT_TRUE(session.AddImu({100.25, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_FALSE(session.AddImu({100., Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_EQ(session.Update({}), SyncStatus::kReady);
  session.Finish();
}

TEST(SystemStepTest, TransportRangeAllowsUnsignedSecondsAndRejectsCarry) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.imu_time_range = {0, 4294967296.0};
  LivoSystem unsigned_session(options);
  ASSERT_TRUE(unsigned_session.AddLidar(test::Scan(2147483664.0)));
  EXPECT_TRUE(unsigned_session.AddImu(
      {2147483664.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_THROW(
      unsigned_session.AddImu({-1., Eigen::Vector3d::Zero(), {0, 0, -9.81}}),
      std::invalid_argument);
  options.exporter.directory /= "bounded";
  options.imu_time_range = {0, 101};
  LivoSystem bounded(options);
  ASSERT_TRUE(bounded.AddLidar(test::Scan(100)));
  EXPECT_THROW(
      bounded.AddImu({100.9999999996, Eigen::Vector3d::Zero(), {0, 0, -9.81}}),
      std::invalid_argument);
  EXPECT_TRUE(
      bounded.AddImu({100.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  unsigned_session.Finish();
  bounded.Finish();
}

TEST(SystemStepTest, RejectedLidarLeavesPendingScansIntact) {
  LivoSystem session(test::Options(FrontendMode::kLidarOnly));
  ASSERT_TRUE(session.AddLidar(test::Scan(100)));
  EXPECT_FALSE(session.AddLidar({99, {}}));
  std::vector<double> timestamps;
  const auto collect = [&](const auto& result, const auto&, double) {
    timestamps.push_back(result.timestamp);
  };
  EXPECT_EQ(session.Update(collect), SyncStatus::kReady);
  ASSERT_EQ(timestamps.size(), 1u);
  EXPECT_DOUBLE_EQ(timestamps.back(), 100.125);
  ASSERT_TRUE(session.AddLidar(test::Scan(200)));
  EXPECT_FALSE(session.AddLidar(test::Scan(199)));
  session.ProcessAvailable(collect);
  ASSERT_EQ(timestamps.size(), 2u);
  EXPECT_DOUBLE_EQ(timestamps.back(), 200.125);
  session.Finish();
}

TEST(SystemStepTest, QueuedLidarRollbackDoesNotReplaceValidScan) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.sensor_buffer.max_lidar_scans = 1;
  LivoSystem system(options);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  ASSERT_TRUE(system.Enqueue(test::Scan(99)));

  const auto step = system.ProcessSensors({});
  EXPECT_EQ(step.sync_status, SyncStatus::kWaiting);
  EXPECT_FALSE(step.needs_sensor_step);
  EXPECT_EQ(system.GetSlamStatus().lidar_rollback_rejections, 1u);
  EXPECT_EQ(system.GetSensorQueueStats()[0].system_rejected, 1u);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 1u);
  ASSERT_TRUE(
      system.AddImu({100.0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.AddImu({100.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_EQ(system.Update({}), SyncStatus::kReady);
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 0u);
  system.Finish();
}

TEST(SystemStepTest, InitialImuWindowDoesNotPublishAnEstimate) {
  FlushStageTimings();
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.stage_timing = true;
  LivoSystem session(options);
  ASSERT_TRUE(session.AddLidar(test::Scan(100)));
  for (double t : {100.0625, 100.125}) {
    ASSERT_TRUE(session.AddImu({t, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  }
  int updates = 0;
  EXPECT_EQ(
      session.Update([&](const auto&, const auto&, double) { ++updates; }),
      SyncStatus::kReady);
  EXPECT_EQ(updates, 0);
  session.Finish();
  testing::internal::CaptureStderr();
  FlushStageTimings();
  const auto log = testing::internal::GetCapturedStderr();
  EXPECT_TRUE(std::regex_search(
      log, std::regex("stage=frontend_process[^\\n]* update_id=0 kind=none")));
}

TEST(SystemStepTest, RepeatedVisualUpdatesConsumeCloudsWithoutRosPublishers) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.colorizer.scan_interval = 4;
  LivoSystem session(options);
  int visual = 0, lidar = 0;
  std::vector<std::size_t> cloud_sizes;
  for (int frame = 0; frame < 6; ++frame) {
    const double t = 100 + frame * .25;
    ASSERT_TRUE(session.AddLidar(test::Scan(t)));
    for (double offset : {.0625, .125, .1875}) {
      session.AddImu({t + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}});
    }
    ASSERT_TRUE(
        session.AddImage({t + .125, test_data::MakeImage(512, 512, 3)}));
    session.ProcessAvailable(
        [&](const auto& result, const auto& prepared, double) {
          EXPECT_TRUE(result.estimate.cov.allFinite());
          if (result.kind == UpdateKind::kVisual) {
            ++visual;
            cloud_sizes.push_back(prepared->size());
          } else {
            ++lidar;
          }
        });
  }
  EXPECT_GT(lidar, 2);
  EXPECT_GT(visual, 2);
  EXPECT_NE(std::find(cloud_sizes.begin(), cloud_sizes.end(), 0),
            cloud_sizes.end());
  EXPECT_TRUE(std::any_of(cloud_sizes.begin(), cloud_sizes.end(),
                          [](auto size) { return size > 0; }));
  session.Finish();
  EXPECT_GT(
      std::filesystem::file_size(options.exporter.directory / "mat_out.txt"),
      0u);
}

TEST(SystemTest, DrainSensorsDeliversPendingVisual) {
  for (const bool enqueue : {false, true}) {
    SCOPED_TRACE(enqueue);
    LivoSystem system(test::Options(FrontendMode::kLidarInertialVisual));
    for (int frame = 0; frame < 4; ++frame) {
      const double timestamp = 100 + frame * 0.25;
      ASSERT_TRUE(system.AddLidar(test::Scan(timestamp)));
      for (const double offset : {0.0625, 0.125, 0.1875}) {
        ASSERT_TRUE(system.AddImu(
            {timestamp + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
      }
      ASSERT_TRUE(system.AddImage(
          {timestamp + 0.125, test_data::MakeImage(512, 512, 3)}));
      system.ProcessAvailable({});
    }

    constexpr double kScanTime = 101.0;
    constexpr double kImageTime = kScanTime + 0.125;
    ASSERT_TRUE(system.AddLidar(test::Scan(kScanTime)));
    ASSERT_TRUE(
        system.AddImu({kImageTime, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    system.ProcessAvailable({});
    TimedImage image{kImageTime, test_data::MakeImage(512, 512, 3)};
    std::vector<UpdateKind> updates;
    const auto collect = [&](const auto& result, const auto&, double) {
      EXPECT_DOUBLE_EQ(result.timestamp, kImageTime);
      updates.push_back(result.kind);
    };
    if (enqueue) {
      ASSERT_TRUE(system.Enqueue(std::move(image)));
      ASSERT_EQ(system.ProcessSensors(collect).sync_status, SyncStatus::kReady);
    } else {
      ASSERT_TRUE(system.AddImage(std::move(image)));
      ASSERT_EQ(system.Update(collect), SyncStatus::kReady);
    }
    ASSERT_EQ(updates, std::vector<UpdateKind>{UpdateKind::kLidarInertial});

    EXPECT_FALSE(system.AddLidar(test::Scan(99)));
    system.DrainSensors(collect);
    system.DrainSensors(collect);
    EXPECT_EQ(updates, (std::vector<UpdateKind>{UpdateKind::kLidarInertial,
                                                UpdateKind::kVisual}));
    system.Finish();
    EXPECT_TRUE(system.IsFinished());
  }
}

TEST(SystemTest, RejectsEarlyAndReverseDataWithoutBlockingValidScan) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.buffer_before_first_lidar = false;
  LivoSystem session(options);
  EXPECT_FALSE(session.AddImu({100, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_TRUE(session.AddLidar(test::Scan(100)));
  EXPECT_TRUE(session.AddImu({100.1, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_FALSE(session.AddImu({99, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_FALSE(session.AddLidar({99, {}}));
  session.Finish();
}

TEST(SystemTest, StartupOrderDoesNotChangeInitialLivoResults) {
  struct Observation {
    double timestamp;
    UpdateKind kind;
    Eigen::Vector3d position;
    Eigen::Matrix3d rotation;
  };
  struct RunResult {
    std::vector<Observation> observations;
    std::array<std::string, 3> files;
  };
  const auto run = [](bool measurements_first) {
    auto options = test::Options(FrontendMode::kLidarInertialVisual);
    LivoSystem system(options);
    RunResult run_result;
    const auto collect = [&](const auto& result, const auto&, double) {
      run_result.observations.push_back({result.timestamp, result.kind,
                                         result.estimate.pos_end,
                                         result.estimate.rot_end});
    };
    const auto input_measurements = [&](int frame) {
      const double time = 100 + frame * .25;
      for (double offset : {.0625, .125, .1875}) {
        EXPECT_TRUE(
            system.AddImu({time + offset,
                           Eigen::Vector3d::Zero(),
                           {0.01 * frame + offset, 0.02 * offset, -9.81}}));
      }
      EXPECT_TRUE(
          system.AddImage({time + .125, test_data::MakeImage(512, 512, 3)}));
    };
    if (measurements_first) input_measurements(0);
    EXPECT_TRUE(system.AddLidar(test::Scan(100)));
    if (!measurements_first) input_measurements(0);
    system.ProcessAvailable(collect);
    for (int frame = 1; frame < 6; ++frame) {
      EXPECT_TRUE(system.AddLidar(test::Scan(100 + frame * .25)));
      input_measurements(frame);
      system.ProcessAvailable(collect);
    }
    system.Finish();
    const std::array<const char*, 3> names = {"mat_pre.txt", "mat_out.txt",
                                              "imu.txt"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      std::ifstream stream(options.exporter.directory / names[i]);
      EXPECT_TRUE(stream.good());
      run_result.files[i] = std::string(std::istreambuf_iterator<char>(stream),
                                        std::istreambuf_iterator<char>());
    }
    return run_result;
  };

  const auto lidar_first = run(false);
  const auto measurements_first = run(true);
  ASSERT_GT(lidar_first.observations.size(), 2u);
  ASSERT_EQ(lidar_first.observations.size(),
            measurements_first.observations.size());
  for (std::size_t i = 0; i < lidar_first.observations.size(); ++i) {
    const auto& expected = lidar_first.observations[i];
    const auto& actual = measurements_first.observations[i];
    EXPECT_DOUBLE_EQ(actual.timestamp, expected.timestamp);
    EXPECT_EQ(actual.kind, expected.kind);
    EXPECT_TRUE(actual.position.isApprox(expected.position, 0));
    EXPECT_TRUE(actual.rotation.isApprox(expected.rotation, 0));
  }
  EXPECT_EQ(lidar_first.files, measurements_first.files);
}

TEST(SystemTest, StartupBufferRetainsRecentSamplesWithinLimits) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  LivoSystem system(options);
  auto reference_options = options;
  reference_options.exporter.directory /= "retained-suffix";
  LivoSystem reference(reference_options);
  const auto image = test_data::MakeImage(512, 512, 3);
  for (int i = 0; i < 2001; ++i) {
    const double timestamp = (i < 3 ? 95.0 : 100.0) + i * .001;
    ASSERT_TRUE(system.AddImu(
        {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    if (i >= 3)
      ASSERT_TRUE(reference.AddImu(
          {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  }
  for (int i = 0; i < 9; ++i) {
    const double timestamp = (i < 2 ? 95.0 : 100.0) + i * .03;
    ASSERT_TRUE(system.AddImage({timestamp, image}));
    if (i >= 2) ASSERT_TRUE(reference.AddImage({timestamp, image}));
  }
  auto stats = system.GetStartupBufferStats();
  EXPECT_EQ(stats.pending_imu, 2000u);
  EXPECT_EQ(stats.pending_images, 8u);
  EXPECT_EQ(stats.evicted_imu, 1u);
  EXPECT_EQ(stats.evicted_images, 1u);
  EXPECT_FALSE(system.AddLidar({99, {}}));
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 2000u);
  EXPECT_TRUE(system.AddLidar(test::Scan(100)));
  stats = system.GetStartupBufferStats();
  EXPECT_EQ(stats.pending_imu, 0u);
  EXPECT_EQ(stats.pending_images, 0u);
  EXPECT_EQ(stats.evicted_imu, 3u);
  EXPECT_EQ(stats.evicted_images, 2u);
  EXPECT_EQ(stats.rejected_imu, 0u);
  ASSERT_TRUE(reference.AddLidar(test::Scan(100)));
  ASSERT_TRUE(system.AddLidar(test::Scan(100.25)));
  ASSERT_TRUE(reference.AddLidar(test::Scan(100.25)));
  system.ProcessAvailable({});
  reference.ProcessAvailable({});
  system.Finish();
  reference.Finish();
  for (const char* name : {"mat_pre.txt", "mat_out.txt", "imu.txt"}) {
    std::ifstream actual(options.exporter.directory / name);
    std::ifstream expected(reference_options.exporter.directory / name);
    ASSERT_TRUE(actual.good());
    ASSERT_TRUE(expected.good());
    EXPECT_EQ(std::string(std::istreambuf_iterator<char>(actual), {}),
              std::string(std::istreambuf_iterator<char>(expected), {}));
  }
}

TEST(SystemTest, StartupCapacityAllowsHandoffWithCorrectedImuTimes) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.sensor_buffer = {2, 2, 2, .25};
  options.driver_fix = true;
  LivoSystem system(options);
  for (double timestamp : {90.0, 95.0625, 100.125}) {
    ASSERT_TRUE(system.AddImu(
        {timestamp, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  }
  const auto image = test_data::MakeImage(512, 512, 3);
  for (double timestamp : {99.9375, 100.0625, 100.125}) {
    ASSERT_TRUE(system.AddImage({timestamp, image}));
  }
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 2u);
  EXPECT_EQ(system.GetStartupBufferStats().pending_images, 2u);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  const auto stats = system.GetStartupBufferStats();
  EXPECT_EQ(stats.pending_imu, 0u);
  EXPECT_EQ(stats.pending_images, 0u);
  EXPECT_EQ(stats.evicted_imu, 1u);
  EXPECT_EQ(stats.evicted_images, 1u);
  EXPECT_EQ(stats.rejected_imu, 0u);
  EXPECT_EQ(system.Update({}), SyncStatus::kReady);
  system.Finish();
}

TEST(SystemTest, StartupBufferRejectsInvalidInputWithoutChangingState) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.imu_time_range = {0, 101};
  LivoSystem system(options);
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(system.AddImu({100, {invalid, 0, 0}, {0, 0, -9.81}}));
  EXPECT_THROW(system.AddImu({invalid, Eigen::Vector3d::Zero(), {0, 0, -9.81}}),
               std::invalid_argument);
  EXPECT_THROW(system.AddImu({-1, Eigen::Vector3d::Zero(), {0, 0, -9.81}}),
               std::invalid_argument);
  EXPECT_FALSE(system.AddImage({invalid, test_data::MakeImage(512, 512, 3)}));
  const auto stats = system.GetStartupBufferStats();
  EXPECT_EQ(stats.pending_imu, 0u);
  EXPECT_EQ(stats.pending_images, 0u);
  EXPECT_EQ(stats.evicted_imu, 0u);
  EXPECT_EQ(stats.evicted_images, 0u);
  system.Finish();
}

TEST(SystemTest, NegativeLidarTimeDoesNotReleaseStartupData) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  LivoSystem system(options);
  ASSERT_TRUE(system.AddImu({100, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.AddLidar(test::Scan(-.5)));
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 1u);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 0u);
  ASSERT_TRUE(system.AddImu({100.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_EQ(system.Update({}), SyncStatus::kReady);
  EXPECT_EQ(system.Update({}), SyncStatus::kWaiting);
  system.Finish();
}

TEST(SystemTest, LidarRollbackKeepsImuAnchor) {
  for (bool startup_buffer : {true, false}) {
    SCOPED_TRACE(startup_buffer);
    auto options = test::Options(FrontendMode::kLidarInertial);
    options.driver_fix = true;
    options.imu_time_range.minimum = 0;
    options.buffer_before_first_lidar = startup_buffer;
    LivoSystem system(options);
    ASSERT_TRUE(system.AddLidar(test::Scan(100)));
    ASSERT_TRUE(system.AddImu({100.0, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    EXPECT_FALSE(system.AddLidar(test::Scan(-0.25)));
    ASSERT_TRUE(
        system.AddImu({100.125, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    EXPECT_EQ(system.Update({}), SyncStatus::kReady);
    ASSERT_TRUE(system.AddLidar(test::Scan(100.75)));
    ASSERT_TRUE(
        system.AddImu({100.875, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 0u);
    EXPECT_EQ(system.Update({}), SyncStatus::kReady);
    system.Finish();
  }
}

TEST(SystemTest, RejectsRollbackAfterNegativeOne) {
  LivoSystem system(test::Options(FrontendMode::kLidarOnly));
  ASSERT_TRUE(system.AddLidar(test::Scan(-1.0)));
  EXPECT_FALSE(system.AddLidar(test::Scan(-1.25)));
  ASSERT_TRUE(system.AddLidar(test::Scan(-0.75)));
  EXPECT_EQ(system.GetSensorBufferCounts().lidar, 2u);
  EXPECT_EQ(system.GetSlamStatus().lidar_rollback_rejections, 1u);
  system.Finish();
}

TEST(SystemTest, StartupBufferCanPreserveLegacyInputBehavior) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.buffer_before_first_lidar = false;
  LivoSystem system(options);
  const auto image = test_data::MakeImage(512, 512, 3);
  EXPECT_FALSE(system.AddImu({100.1, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_FALSE(system.AddImage({100.1, image}));
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  EXPECT_TRUE(system.AddImu({100.1, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_TRUE(system.AddImage({100.1, image}));
  const auto stats = system.GetStartupBufferStats();
  EXPECT_EQ(stats.buffered_imu, 0u);
  EXPECT_EQ(stats.buffered_images, 0u);
  system.Finish();
}

TEST(SystemTest, StartupImagesPreserveSamplingAndTimeChecks) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  LivoSystem normal(options);
  const auto image = test_data::MakeImage(512, 512, 3);
  EXPECT_TRUE(normal.AddImage({100.1, image}));
  EXPECT_FALSE(normal.AddImage({100.1, image}));
  EXPECT_FALSE(normal.AddImage({100.11, image}));
  EXPECT_FALSE(normal.AddImage({100.08, image}));
  EXPECT_TRUE(normal.AddImage({100.2, image}));
  EXPECT_EQ(normal.GetStartupBufferStats().buffered_images, 2u);
  ASSERT_TRUE(normal.AddLidar(test::Scan(100)));
  EXPECT_TRUE(normal.AddImage({100.3, image}));
  normal.Finish();

  options.hilti = true;
  options.exporter.directory /= "startup-hilti";
  LivoSystem hilti(options);
  for (int i = 1; i <= 4; ++i)
    EXPECT_EQ(hilti.AddImage({100 + i * .05, image}), i == 4);
  EXPECT_EQ(hilti.GetStartupBufferStats().buffered_images, 1u);
  ASSERT_TRUE(hilti.AddLidar(test::Scan(100)));
  for (int i = 5; i <= 8; ++i)
    EXPECT_EQ(hilti.AddImage({100 + i * .05, image}), i == 8);
  hilti.Finish();
}

TEST(SystemTest, SealingWithoutLidarReleasesStartupMeasurements) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  LivoSystem system(options);
  ASSERT_TRUE(system.AddImu({100, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(system.AddImage({100, test_data::MakeImage(512, 512, 3)}));
  ASSERT_EQ(system.GetStartupBufferStats().pending_imu, 1u);
  ASSERT_EQ(system.GetStartupBufferStats().pending_images, 1u);
  system.SealInput();
  EXPECT_EQ(system.GetStartupBufferStats().pending_imu, 0u);
  EXPECT_EQ(system.GetStartupBufferStats().pending_images, 0u);
  EXPECT_THROW(system.AddImu({}), std::logic_error);
  system.Finish();
}

TEST(SystemTest, StartupImuCorrectionUsesFirstLidarAnchor) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.driver_fix = true;
  options.imu_time_offset = .25;
  LivoSystem lidar_first(options);
  options.exporter.directory /= "imu-first";
  LivoSystem imu_first(options);
  const std::array<double, 3> timestamps = {100.1, 100.25, 100.5};
  ASSERT_TRUE(lidar_first.AddLidar(test::Scan(.975)));
  for (double time : timestamps) {
    ASSERT_TRUE(
        lidar_first.AddImu({time, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    ASSERT_TRUE(
        imu_first.AddImu({time, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  }
  ASSERT_TRUE(imu_first.AddLidar(test::Scan(.975)));
  EXPECT_EQ(lidar_first.Update({}), SyncStatus::kReady);
  EXPECT_EQ(imu_first.Update({}), SyncStatus::kReady);
  EXPECT_EQ(imu_first.GetStartupBufferStats().rejected_imu, 0u);
  ASSERT_TRUE(lidar_first.AddLidar(test::Scan(1.225)));
  ASSERT_TRUE(imu_first.AddLidar(test::Scan(1.225)));
  ASSERT_TRUE(
      lidar_first.AddImu({100.75, Eigen::Vector3d::Zero(), {0.1, 0, -9.81}}));
  ASSERT_TRUE(
      imu_first.AddImu({100.75, Eigen::Vector3d::Zero(), {0.1, 0, -9.81}}));
  EXPECT_EQ(lidar_first.Update({}), SyncStatus::kReady);
  EXPECT_EQ(imu_first.Update({}), SyncStatus::kReady);
  lidar_first.Finish();
  imu_first.Finish();
  for (const char* name : {"mat_pre.txt", "mat_out.txt", "imu.txt"}) {
    std::ifstream expected(options.exporter.directory.parent_path() / name);
    std::ifstream actual(options.exporter.directory / name);
    ASSERT_TRUE(expected.good());
    ASSERT_TRUE(actual.good());
    EXPECT_EQ(std::string(std::istreambuf_iterator<char>(actual), {}),
              std::string(std::istreambuf_iterator<char>(expected), {}));
  }
}

TEST(SystemTest, StartupImuRejectsOnlyBadCorrectedOrReversedSamples) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.driver_fix = true;
  options.imu_time_range = {0, 101};
  LivoSystem out_of_range(options);
  ASSERT_TRUE(
      out_of_range.AddImu({100.4, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_TRUE(out_of_range.AddLidar(test::Scan(100.975)));
  EXPECT_EQ(out_of_range.GetStartupBufferStats().rejected_imu, 1u);
  EXPECT_EQ(out_of_range.GetStartupBufferStats().pending_imu, 0u);
  out_of_range.Finish();

  options.imu_time_range = {0, 1000};
  options.exporter.directory /= "reversed";
  LivoSystem reversed(options);
  ASSERT_TRUE(
      reversed.AddImu({100.25, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  ASSERT_TRUE(reversed.AddImu({100.1, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  EXPECT_TRUE(reversed.AddLidar(test::Scan(.975)));
  EXPECT_EQ(reversed.GetStartupBufferStats().rejected_imu, 1u);
  reversed.Finish();
}

TEST(SystemTest, BatchPropagationConsumesEveryImuInOrder) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.propagate_imu = true;
  LivoSystem batch(options);
  options.exporter.directory /= "stream";
  LivoSystem stream(options);
  for (double scan_time : {100.0, 100.25}) {
    for (auto* system : {&batch, &stream}) {
      ASSERT_TRUE(system->AddLidar(test::Scan(scan_time)));
      for (double offset : {.0625, .125}) {
        ASSERT_TRUE(system->AddImu(
            {scan_time + offset, Vector3d::Zero(), {0, 0, -9.81}}));
      }
      ASSERT_EQ(system->Update({}), SyncStatus::kReady);
    }
  }
  for (int round = 0; round < 2; ++round) {
    const double base = round == 0 ? 100.375 : 100.625;
    for (auto* system : {&batch, &stream}) {
      ASSERT_TRUE(
          system->AddImu({base + 1.0 / 64, Vector3d::Zero(), {0, 0, -9.81}}));
      ASSERT_TRUE(system->PropagateLatest());
    }
    const std::array<Imu, 5> samples = {
        {{base + 2.0 / 64, {2, 0, 0}, {1, 0, -9.81}},
         {base + 3.0 / 64, {4, 0, 0}, {0, 1, -9.81}},
         {base + 3.0 / 64, {0, 0, 9}, {0, 0, -9.81}},
         {base + 4.0 / 64, {0, 3, 0}, {1, 0, -9.81}},
         {base + 5.0 / 64, {0, 5, 0}, {0, 1, -9.81}}}};
    std::optional<PropagationResult> expected;
    for (const auto& imu : samples) {
      ASSERT_TRUE(batch.AddImu(imu));
      ASSERT_TRUE(stream.AddImu(imu));
      expected = stream.PropagateLatest();
      ASSERT_TRUE(expected);
      EXPECT_FALSE(stream.PropagateLatest());
    }
    const auto actual = batch.PropagateLatest();
    ASSERT_TRUE(actual);
    EXPECT_DOUBLE_EQ(actual->timestamp, samples.back().timestamp);
    EXPECT_TRUE(actual->state.rot_end.isApprox(expected->state.rot_end, 1e-12));
    EXPECT_TRUE(actual->state.pos_end.isApprox(expected->state.pos_end, 1e-12));
    EXPECT_TRUE(actual->state.vel_end.isApprox(expected->state.vel_end, 1e-12));
    EXPECT_FALSE(batch.PropagateLatest());
    if (round == 0) {
      for (auto* system : {&batch, &stream}) {
        ASSERT_TRUE(system->AddLidar(test::Scan(100.5)));
        ASSERT_TRUE(
            system->AddImu({100.5625, Vector3d::Zero(), {0, 0, -9.81}}));
        ASSERT_TRUE(system->AddImu({100.625, Vector3d::Zero(), {0, 0, -9.81}}));
        ASSERT_EQ(system->Update({}), SyncStatus::kReady);
      }
    }
  }
  batch.Finish();
  stream.Finish();
}

TEST(SystemTest, IndependentPropagationCursors) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.propagate_imu = true;
  LivoSystem a(options);
  options.exporter.directory /= "second";
  LivoSystem b(options);
  for (int frame = 0; frame < 3; ++frame) {
    double t = 100 + frame * .25;
    for (auto* session : {&a, &b}) {
      ASSERT_TRUE(session->AddLidar(test::Scan(t)));
      session->AddImu({t + .0625, Eigen::Vector3d::Zero(), {0, 0, -9.81}});
      session->AddImu({t + .125, Eigen::Vector3d::Zero(), {0, 0, -9.81}});
      session->ProcessAvailable([](const auto&, const auto&, double) {});
      session->AddImu({t + .1875, Eigen::Vector3d::Zero(), {1, 0, -9.81}});
    }
    auto first = a.PropagateLatest(), second = b.PropagateLatest();
    if (frame == 0) {
      EXPECT_FALSE(first);
      EXPECT_FALSE(second);
      continue;
    }
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    EXPECT_TRUE(first->state.pos_end == second->state.pos_end);
    EXPECT_FALSE(a.PropagateLatest());
    EXPECT_FALSE(b.PropagateLatest());
  }
  a.Finish();
  b.Finish();
}

TEST(SystemTest, PropagationBudgetKeepsImuAtTheLatestEstimateBoundary) {
  for (const bool publish_before_overflow : {false, true}) {
    auto options = test::Options(FrontendMode::kLidarInertial);
    options.sensor_buffer.max_imu_samples = 2;
    options.propagate_imu = true;
    LivoSystem system(options);
    for (const double time : {100.0, 100.25}) {
      ASSERT_TRUE(system.AddLidar(test::Scan(time)));
      for (const double offset : {.0625, .125}) {
        ASSERT_TRUE(system.AddImu(
            {time + offset, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
      }
      ASSERT_EQ(system.Update({}), SyncStatus::kReady);
    }
    ASSERT_TRUE(system.AddImu(
        {100.4375, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
    if (publish_before_overflow) {
      const auto propagation = system.PropagateLatest();
      ASSERT_TRUE(propagation);
      EXPECT_DOUBLE_EQ(propagation->timestamp, 100.4375);
    }
    try {
      system.AddImu({100.5, Eigen::Vector3d::Zero(), {0, 0, -9.81}});
      ADD_FAILURE() << "The propagation queue should exceed its IMU limit";
    } catch (const std::overflow_error& error) {
      EXPECT_NE(std::string(error.what()).find("IMU propagation"),
                std::string::npos);
    }
  }
}

TEST(SystemTest, PropagationRetainsImuForBackToBackLidarEstimates) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  options.propagate_imu = true;
  LivoSystem system(options);
  ASSERT_TRUE(system.AddLidar(test::Scan(100)));
  for (double time : {100.0625, 100.125}) {
    ASSERT_TRUE(system.AddImu({time, Eigen::Vector3d::Zero(), {0, 0, -9.81}}));
  }
  ASSERT_EQ(system.Update({}), SyncStatus::kReady);
  // Overlapping scans can finish out of order even with ordered start times.
  auto long_scan = test::Scan(100.25);
  for (auto& point : std::get<std::vector<LivoxPoint>>(long_scan.points)) {
    point.offset_time *= 2;
  }
  ASSERT_TRUE(system.AddLidar(long_scan));
  const std::array<Imu, 3> imu = {{{100.46875, {0, 0, 1}, {0, 0, -9.81}},
                                   {100.5, {0, 0, 0}, {0, 0, -9.81}},
                                   {100.625, {0, 0, 0}, {0, 0, -9.81}}}};
  for (const auto& sample : imu) ASSERT_TRUE(system.AddImu(sample));
  std::optional<FilterState> estimate;
  ASSERT_EQ(system.Update([&](const auto& result, const auto&, double) {
    EXPECT_DOUBLE_EQ(result.timestamp, 100.5);
    estimate = result.estimate;
  }),
            SyncStatus::kReady);
  ASSERT_TRUE(system.AddLidar(test::Scan(100.3125)));
  bool called = false;
  EXPECT_EQ(
      system.Update([&](const auto&, const auto&, double) { called = true; }),
      SyncStatus::kStaleCloud);
  EXPECT_FALSE(called);
  ASSERT_TRUE(estimate);
  PropagateImu(&*estimate, 0.125, imu.back().linear_acceleration,
               imu.back().angular_velocity, 9.81);
  const auto propagation = system.PropagateLatest();
  ASSERT_TRUE(propagation);
  EXPECT_TRUE(propagation->state.rot_end.isApprox(estimate->rot_end, 1e-12));
  system.Finish();
}

TEST(SystemTest, ImageRejectionAndHiltiCountersBelongToEachInstance) {
  auto options = test::Options(FrontendMode::kLidarInertialVisual);
  options.buffer_before_first_lidar = false;
  LivoSystem normal(options);
  const auto image = test_data::MakeImage(512, 512, 3);
  EXPECT_FALSE(normal.AddImage({100.1, image}));
  ASSERT_TRUE(normal.AddLidar(test::Scan(100)));
  EXPECT_TRUE(normal.AddImage({100.1, image}));
  EXPECT_FALSE(normal.AddImage({100.1, image}));
  EXPECT_FALSE(normal.AddImage({100.11, image}));
  EXPECT_FALSE(normal.AddImage({100.08, image}));
  EXPECT_TRUE(normal.AddImage({100.2, image}));
  normal.Finish();
  options.hilti = true;
  options.exporter.directory /= "hilti-first";
  LivoSystem first(options);
  options.exporter.directory /= "hilti-second";
  LivoSystem second(options);
  ASSERT_TRUE(first.AddLidar(test::Scan(100)));
  ASSERT_TRUE(second.AddLidar(test::Scan(100)));
  for (int i = 1; i <= 4; ++i) {
    EXPECT_EQ(first.AddImage({100 + i * .05, image}), i == 4);
    EXPECT_EQ(second.AddImage({100 + i * .05, image}), i == 4);
  }
  first.Finish();
  second.Finish();
}
void ExpectSameStates(const std::vector<FrontendResult>& reference,
                      const std::vector<FrontendResult>& actual) {
  ASSERT_EQ(reference.size(), actual.size());
  ASSERT_GT(reference.size(), 2u);
  for (std::size_t i = 0; i < reference.size(); ++i) {
    EXPECT_DOUBLE_EQ(reference[i].timestamp, actual[i].timestamp);
    const auto& a = reference[i].estimate;
    const auto& b = actual[i].estimate;
    EXPECT_TRUE(a.rot_end == b.rot_end);
    EXPECT_TRUE(a.pos_end == b.pos_end);
    EXPECT_TRUE(a.vel_end == b.vel_end);
    EXPECT_TRUE(a.bias_a == b.bias_a);
    EXPECT_TRUE(a.bias_g == b.bias_g);
    EXPECT_TRUE(a.gravity == b.gravity);
    EXPECT_TRUE(a.cov == b.cov);
    EXPECT_DOUBLE_EQ(a.inv_expo_time, b.inv_expo_time);
    EXPECT_TRUE(b.pos_end.allFinite() && b.cov.allFinite());
  }
}

TEST(SystemTest, RejectingNonfiniteImuLeavesValidSequenceUnchanged) {
  auto options = test::Options(FrontendMode::kLidarInertial);
  LivoSystem reference(options);
  options.exporter.directory /= "injected";
  LivoSystem actual(options);
  std::vector<FrontendResult> expected, observed;
  for (int frame = 0; frame < 6; ++frame) {
    const double t = 100 + frame * .25;
    reference.AddLidar(test::Scan(t));
    actual.AddLidar(test::Scan(t));
    for (int axis = 0; axis < 6; ++axis) {
      Imu invalid{t + 1000, Eigen::Vector3d::Zero(), {0, 0, -9.81}};
      if (axis < 3)
        invalid.angular_velocity[axis] =
            std::numeric_limits<double>::quiet_NaN();
      else
        invalid.linear_acceleration[axis - 3] =
            std::numeric_limits<double>::infinity();
      ASSERT_FALSE(actual.AddImu(invalid));
    }
    for (double offset : {.0625, .125, .1875}) {
      const Imu imu{
          t + offset, Eigen::Vector3d::Zero(), {frame * .01, 0, -9.81}};
      ASSERT_TRUE(reference.AddImu(imu));
      ASSERT_TRUE(actual.AddImu(imu));
    }
    reference.ProcessAvailable(
        [&](const auto& r, const auto&, double) { expected.push_back(r); });
    actual.ProcessAvailable(
        [&](const auto& r, const auto&, double) { observed.push_back(r); });
  }
  ExpectSameStates(expected, observed);
  reference.Finish();
  actual.Finish();
}

TEST(SystemTest, AppliesImuOffsetAndDriverCorrectionAtActualIngress) {
  struct Case {
    double begin;
    double offset;
    double raw_delta;
    bool driver;
  };
  // Corrected reference stamps are dyadic fractions. The final case crosses
  // a whole-second nanosecond carry: 1000.999999999 - (-0.6ns) -> 1001.
  for (const auto& c :
       std::vector<Case>{{1000, .03, .03, false},
                         {1700000000, .03, -512 + .03, true},
                         {1000.9375, -.0000000006, -.000000001, false}}) {
    SCOPED_TRACE(c.begin);
    auto options = test::Options(FrontendMode::kLidarInertial);
    LivoSystem reference(options);
    options.exporter.directory /= "corrected";
    options.imu_time_offset = c.offset;
    options.driver_fix = c.driver;
    LivoSystem actual(options);
    std::vector<FrontendResult> expected, observed;
    for (int frame = 0; frame < 6; ++frame) {
      const double t = c.begin + frame * .25;
      reference.AddLidar(test::Scan(t));
      actual.AddLidar(test::Scan(t));
      for (double offset : {.0625, .125, .1875}) {
        Imu imu{t + offset, Eigen::Vector3d::Zero(), {frame * .01, 0, -9.81}};
        ASSERT_TRUE(reference.AddImu(imu));
        imu.timestamp = (t + offset + c.raw_delta);
        ASSERT_TRUE(actual.AddImu(imu));
      }
      Imu reverse{
          (t + .04 + c.raw_delta), Eigen::Vector3d::Zero(), {0, 0, -9.81}};
      EXPECT_FALSE(actual.AddImu(reverse));
      reference.ProcessAvailable(
          [&](const auto& r, const auto&, double) { expected.push_back(r); });
      actual.ProcessAvailable(
          [&](const auto& r, const auto&, double) { observed.push_back(r); });
    }
    ExpectSameStates(expected, observed);
    reference.Finish();
    actual.Finish();
  }
}

}  // namespace
}  // namespace livo_atlas
