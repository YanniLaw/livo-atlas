#ifndef LIVO_ATLAS_FRONTEND_DIAGNOSTICS_H_
#define LIVO_ATLAS_FRONTEND_DIAGNOSTICS_H_

#include <optional>
#include <string>

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>

namespace livo_atlas {

struct LioEstimationTiming {
  double setup_seconds = 0.0;
  double residual_preparation_seconds = 0.0;
  double residual_search_seconds = 0.0;
  double jacobian_seconds = 0.0;
  double ekf_update_seconds = 0.0;
  int iterations = 0;
};

struct LioTiming {
  double imu_deskew_seconds = 0.0;
  double cloud_preparation_seconds = 0.0;
  double state_estimation_seconds = 0.0;
  double map_update_seconds = 0.0;
  std::optional<double> map_build_seconds;
  LioEstimationTiming estimation;
};

struct VioTiming {
  double imu_seconds = 0.0;
  double image_preparation_seconds = 0.0;
  double map_retrieval_seconds = 0.0;
  double state_estimation_seconds = 0.0;
  // Map updates run before and after visualization; this is their sum.
  double map_update_seconds = 0.0;
  double visualization_seconds = 0.0;
};

struct ImuDiagnostic {
  double relative_time = 0.0;
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
};

struct DebugImage {
  std::string name;
  cv::Mat image;
};

struct PlaneVisualization {
  int id = 0;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d x_axis = Eigen::Vector3d::UnitX();
  Eigen::Vector3d y_axis = Eigen::Vector3d::UnitY();
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  Eigen::Vector3d variance_diagonal = Eigen::Vector3d::Zero();
  // Minimum, middle and maximum eigenvalues, in this order.
  Eigen::Vector3d eigenvalues = Eigen::Vector3d::Zero();
  bool valid = false;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_FRONTEND_DIAGNOSTICS_H_
