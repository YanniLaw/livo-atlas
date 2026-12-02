#include "livo_atlas/io/livo_exporter.h"

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <limits>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/persistence.hpp>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "livo_atlas/camera/camera_config.h"
#include "livo_atlas/camera/camera_factory.h"
#include "livo_atlas/camera/pinhole_camera.h"
#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/so3_math.h"
#include "livo_atlas/common/timing.h"
#include "livo_atlas/io/dataset_metadata.h"
#include "livo_atlas/io/image_writer.h"

namespace livo_atlas {
namespace {

namespace fs = std::filesystem;

constexpr std::size_t kBytesPerMib = 1024 * 1024;

std::size_t ProductBudget(const ExportOptions& options) {
  return options.max_pending_product_mib * kBytesPerMib;
}

bool ChargeBytes(std::size_t count, std::size_t element_size,
                 std::size_t& remaining) {
  if (count > remaining / element_size) return false;
  remaining -= count * element_size;
  return true;
}

bool ChargeImage(const cv::Mat& image, std::size_t& remaining) {
  return image.empty() ||
         ChargeBytes(image.total(), image.elemSize(), remaining);
}

template <typename Cloud>
bool ChargeCloud(const Cloud& cloud, std::size_t& remaining) {
  return !cloud || (ChargeBytes(1, sizeof(*cloud), remaining) &&
                    ChargeBytes(cloud->size(), sizeof(cloud->points[0]),
                                remaining) &&
                    ChargeBytes(cloud->header.frame_id.size(), 1, remaining));
}

void WriteStateRow(std::ostream& stream, double time,
                   const FilterState& state) {
  const Eigen::Vector3d euler = RotationMatrixToEuler(state.rot_end);
  stream << std::setw(20) << time << " " << euler.transpose() * 57.3 << " "
         << state.pos_end.transpose() << " " << state.vel_end.transpose() << " "
         << state.bias_g.transpose() << " " << state.bias_a.transpose() << " "
         << Eigen::Vector3d(state.inv_expo_time, 0, 0).transpose();
}

void WritePose(std::ostream& stream, double timestamp,
               const RigidTransform& pose, bool trailing_space = false) {
  const Eigen::Quaterniond orientation(pose.rotation);
  stream << std::fixed << std::setprecision(6) << timestamp << " "
         << pose.translation[0] << " " << pose.translation[1] << " "
         << pose.translation[2] << " " << orientation.x() << " "
         << orientation.y() << " " << orientation.z() << " " << orientation.w();
  if (trailing_space) stream << " ";
  stream << std::endl;
}

std::string Timestamp(double time) {
  std::ostringstream text;
  text << std::fixed << std::setprecision(6) << time;
  return text.str();
}

template <typename Cloud>
void WriteCloud(const fs::path& path, const Cloud& cloud) {
  try {
    pcl::PCDWriter writer;
    if (writer.writeBinary(path.string(), cloud) != 0) {
      throw std::runtime_error("Cannot write PCD");
    }
  } catch (const std::exception& error) {
    throw std::runtime_error(path.string() + ": " + error.what());
  }
}

}  // namespace

void LivoExporter::Check(const TextFile& file) {
  if (!file.stream) {
    throw std::runtime_error(file.path.string() + ": output stream failed");
  }
}

void LivoExporter::Open(const fs::path& path, TextFile* file) {
  file->path = path;
  try {
    fs::create_directories(path.parent_path());
    file->stream.open(path);
    Check(*file);
  } catch (const std::exception& error) {
    throw std::runtime_error(path.string() + ": " + error.what());
  }
}

void LivoExporter::Close(TextFile* file) {
  if (file->stream.is_open()) {
    file->stream.close();
    Check(*file);
  }
}

void ValidateExportOptions(const ExportOptions& options) {
  if (options.directory.empty()) {
    throw std::invalid_argument("output/directory must not be empty");
  }
  const auto& sequence = options.sequence_name;
  if (sequence.empty() || sequence == "." || sequence == ".." ||
      sequence.find_first_of("/\\") != std::string::npos) {
    throw std::invalid_argument("evo/seq_name must be a single filename");
  }
  if (options.images && options.image_interval <= 0) {
    throw std::invalid_argument("image_save/interval must be positive");
  }
  if (options.max_pending_product_mib <= 0 ||
      static_cast<std::size_t>(options.max_pending_product_mib) >
          std::numeric_limits<std::size_t>::max() / kBytesPerMib) {
    throw std::invalid_argument(
        "output/max_pending_product_mib must be positive and fit in size_t");
  }
  if (options.pcd) {
    if (options.pcd_interval == 0) {
      throw std::invalid_argument("pcd_save/interval must not be zero");
    }
    if (options.pcd_type != 0 && options.pcd_type != 1) {
      throw std::invalid_argument("pcd_save/type must be 0 or 1");
    }
    if (!std::isfinite(options.voxel_size) || options.voxel_size <= 0) {
      throw std::invalid_argument("pcd_save/filter_size_pcd must be positive");
    }
  }
  if (options.colmap) {
    if (options.calibration.camera.model != "Pinhole") {
      throw std::invalid_argument(
          "pcd_save/colmap_output_en requires a Pinhole camera");
    }
    const std::string error = ValidateCameraConfig(options.calibration.camera);
    if (!error.empty()) {
      throw std::invalid_argument("COLMAP camera: " + error);
    }
  }
}

LivoExporter::LivoExporter(const ExportOptions& options) : options_(options) {
  ValidateExportOptions(options_);
  if (options_.colmap) {
    colmap_camera_ = CreateCamera(options_.calibration.camera);
    if (!colmap_camera_) throw std::invalid_argument("Invalid COLMAP camera");
  }
  Open(Path("mat_pre.txt"), &pre_);
  Open(Path("mat_out.txt"), &out_);
  if (options_.trajectory) {
    Open(Path("result") / (options_.sequence_name + ".txt"), &trajectory_);
  }
  if (options_.async_products) WriteProductStatus("running");
  try {
    InitializeProducts();
  } catch (const std::exception& error) {
    if (!options_.async_products) throw;
    product_write_failed_ = true;
    RecordProductError(error.what());
  }
}

void LivoExporter::InitializeProducts() {
  if (options_.pcd) Open(Path("pcd/lidar_poses.txt"), &lidar_poses_);
  if (options_.images) Open(Path("image/image_poses.txt"), &image_poses_);
  if (options_.colmap) InitializeColmap();
}

fs::path LivoExporter::Path(const fs::path& relative) const {
  return options_.directory / relative;
}

void LivoExporter::InitializeColmap() {
  if (options_.pcd) {
    // Preserve the original COLMAP script's reconstruction reset.
    fs::remove_all(Path("Colmap/images"));
    fs::remove_all(Path("Colmap/sparse/0"));
  }
  fs::create_directories(Path("Colmap/images"));
  Open(Path("Colmap/sparse/0/points3D.txt"), &points_);
  Open(Path("Colmap/sparse/0/images.txt"), &colmap_poses_);
  colmap_poses_.stream
      << "# Image list with two lines of data per image:\n"
      << "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, "
         "NAME\n"
      << "#   POINTS2D[] as (X, Y, POINT3D_ID)\n";
  Check(colmap_poses_);
  TextFile camera;
  Open(Path("Colmap/sparse/0/cameras.txt"), &camera);
  const auto& config = options_.calibration.camera;
  camera.stream << "# Camera list with one line of data per camera:\n"
                << "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n"
                << "1 PINHOLE " << static_cast<int>(config.width * config.scale)
                << " " << static_cast<int>(config.height * config.scale) << " "
                << std::fixed << std::setprecision(6)
                << config.fx * config.scale << " " << config.fy * config.scale
                << " " << config.cx * config.scale << " "
                << config.cy * config.scale << std::endl;
  Close(&camera);
}

void LivoExporter::Write(const FrontendResult& result,
                         const ColoredCloud::ConstPtr& colored_cloud) {
  if (closed_) throw std::logic_error("Output writer is closed");
  try {
    WriteStateRow(pre_.stream, result.relative_time, result.prediction);
    pre_.stream << std::endl;
    Check(pre_);
    if (result.imu_initialized && !imu_.stream.is_open()) {
      Open(Path("imu.txt"), &imu_);
    }
    for (const auto& diagnostic : result.imu_diagnostics) {
      imu_.stream << std::setw(10) << diagnostic.relative_time << " "
                  << diagnostic.angular_velocity.transpose() << " "
                  << diagnostic.acceleration.transpose() << std::endl;
      Check(imu_);
    }
    if (!result.updated) return;
    if (result.kind != UpdateKind::kVisual && options_.trajectory) {
      WritePose(trajectory_.stream, result.timestamp,
                {result.estimate.rot_end, result.estimate.pos_end});
      Check(trajectory_);
    }
    ExportProducts(result, colored_cloud);
    WriteStateRow(out_.stream, result.relative_time, result.estimate);
    out_.stream << " " << result.undistorted_cloud->size() << std::endl;
    Check(out_);
  } catch (const std::exception& error) {
    closed_ = true;
    failed_ = true;
    throw std::runtime_error(options_.directory.string() + ": " + error.what());
  }
}

void LivoExporter::ExportProducts(
    const FrontendResult& result, const ColoredCloud::ConstPtr& colored_cloud) {
  ProductJob job;
  job.visual = result.kind == UpdateKind::kVisual;
  job.write_pcd = options_.pcd && colored_cloud &&
                  (options_.pcd_type == 0 || !job.visual);
  job.write_colmap = options_.colmap && job.visual;
  if (options_.images && colored_cloud && job.visual &&
      ++image_count_ >= options_.image_interval) {
    job.write_image = true;
    image_count_ = 0;
  }
  if (!job.write_pcd && !job.write_colmap && !job.write_image &&
      result.debug_images.empty()) {
    return;
  }
  job.timestamp = result.timestamp;
  job.odom_from_imu = {result.estimate.rot_end, result.estimate.pos_end};
  if (job.write_colmap) {
    job.camera_from_world = {
        result.camera_from_world_rotation.toRotationMatrix(),
        result.camera_from_world_translation};
    job.undistort_colmap = result.world_cloud && !result.world_cloud->empty();
  }
  if (job.undistort_colmap || job.write_image) {
    job.color_image = result.color_image;
  }
  if (job.write_pcd) {
    if (options_.pcd_type == 1) {
      job.cloud = result.undistorted_cloud;
    } else if (options_.mode == FrontendMode::kLidarInertialVisual) {
      job.colored_cloud = colored_cloud;
    } else {
      job.cloud = result.world_cloud;
    }
  }
  if (options_.async_products) {
    SubmitProducts(std::move(job), result.debug_images);
  } else {
    WriteProducts(job, result.debug_images);
  }
}

void LivoExporter::SubmitProducts(ProductJob job,
                                  const std::vector<DebugImage>& debug) {
  std::size_t available;
  {
    std::lock_guard<std::mutex> lock(product_mutex_);
    if (!product_error_.empty()) return;
    available = ProductBudget(options_) - pending_bytes_;
  }
  std::size_t remaining = available;
  bool fits = ChargeBytes(1, sizeof(job), remaining) &&
              ChargeImage(job.color_image, remaining) &&
              ChargeCloud(job.cloud, remaining) &&
              ChargeCloud(job.colored_cloud, remaining) &&
              ChargeBytes(debug.size(), sizeof(DebugImage), remaining);
  for (const auto& image : debug) {
    if (!fits) break;
    fits = ChargeBytes(image.name.size(), 1, remaining) &&
           ChargeImage(image.image, remaining);
  }
  if (!fits) {
    RecordProductError("output/max_pending_product_mib exceeded, "
                       "draining already submitted products");
    return;
  }
  job.bytes = available - remaining;
  try {
    // The only producer copies outside the queue lock. The writer can only
    // release bytes while the snapshot is being made.
    job.color_image = job.color_image.clone();
    if (job.cloud) job.cloud.reset(new PointCloud(*job.cloud));
    if (job.colored_cloud) {
      job.colored_cloud.reset(new ColoredCloud(*job.colored_cloud));
    }
    job.debug_images.reserve(debug.size());
    for (const auto& image : debug) {
      job.debug_images.push_back({image.name, image.image.clone()});
    }
    {
      std::lock_guard<std::mutex> lock(product_mutex_);
      if (!product_error_.empty()) return;
      if (!product_thread_.joinable()) {
        product_thread_ = std::thread(&LivoExporter::RunProductWriter, this);
      }
      const auto bytes = job.bytes;
      product_queue_.push_back(std::move(job));
      pending_bytes_ += bytes;
      peak_pending_bytes_ = std::max(peak_pending_bytes_, pending_bytes_);
      ++submitted_jobs_;
    }
    product_ready_.notify_one();
  } catch (const std::exception& error) {
    RecordProductError(error.what());
  }
}

void LivoExporter::RunProductWriter() {
  try {
    while (true) {
      std::size_t bytes;
      {
        std::unique_lock<std::mutex> lock(product_mutex_);
        product_ready_.wait(lock, [this] {
          return product_queue_closed_ || !product_queue_.empty();
        });
        if (product_queue_.empty()) return;
        ProductJob job = std::move(product_queue_.front());
        product_queue_.pop_front();
        lock.unlock();

        WriteProducts(job, job.debug_images);
        bytes = job.bytes;
      }
      std::lock_guard<std::mutex> lock(product_mutex_);
      pending_bytes_ -= bytes;
      ++written_jobs_;
    }
  } catch (const std::exception& error) {
    product_write_failed_ = true;
    RecordProductError(error.what());
    std::lock_guard<std::mutex> lock(product_mutex_);
    product_queue_.clear();
    pending_bytes_ = 0;
  }
}

void LivoExporter::JoinProductWriter(bool discard_pending) {
  if (!product_thread_.joinable()) return;
  {
    std::lock_guard<std::mutex> lock(product_mutex_);
    product_queue_closed_ = true;
    if (discard_pending) product_queue_.clear();
  }
  product_ready_.notify_one();
  product_thread_.join();
}

void LivoExporter::RecordProductError(const std::string& reason) {
  {
    std::lock_guard<std::mutex> lock(product_mutex_);
    if (product_error_.empty()) product_error_ = reason;
  }
  LOG(ERROR) << "Product export incomplete in " << options_.directory << ": "
             << reason;
}

void LivoExporter::WriteProductStatus(const char* status) const {
  const auto path = Path("product_export.yml");
  const auto temporary = Path(".product_export.tmp.yml");
  try {
    dataset_metadata::WriteYaml(temporary, [&](cv::FileStorage& yaml) {
      constexpr std::size_t kMaxReasonBytes = 4095;
      yaml << "status" << status;
      // FileStorage limits the length of YAML strings. Glog has the full error.
      yaml.write("reason", product_error_.size() > kMaxReasonBytes
                               ? "See the log for the full product error"
                               : product_error_);
      yaml << "submitted_jobs" << std::to_string(submitted_jobs_)
           << "written_jobs" << std::to_string(written_jobs_)
           << "discarded_jobs"
           << std::to_string(submitted_jobs_ - written_jobs_)
           << "peak_pending_bytes" << std::to_string(peak_pending_bytes_)
           << "limit_bytes" << std::to_string(ProductBudget(options_));
    });
    fs::rename(temporary, path);
  } catch (const std::exception& error) {
    LOG(ERROR) << path << ": " << error.what();
    std::error_code ignored;
    fs::remove(temporary, ignored);
  }
}

void LivoExporter::WriteProducts(const ProductJob& job,
                                 const std::vector<DebugImage>& debug) {
  if (job.write_colmap) {
    const auto start = StartTiming(options_.stage_timing);
    WriteColmap(job);
    LogStageTiming("export_colmap", start);
  }
  if (job.write_pcd) {
    const auto start = StartTiming(options_.stage_timing);
    WritePcd(job);
    LogStageTiming("export_pcd", start);
  }
  if (job.write_image) {
    const auto start = StartTiming(options_.stage_timing);
    WriteImageFile(Path("image") / (Timestamp(job.timestamp) + ".png"),
                   job.color_image);
    WritePose(image_poses_.stream, job.timestamp, job.odom_from_imu);
    Check(image_poses_);
    LogStageTiming("export_image", start);
  }
  if (!debug.empty()) {
    const auto start = StartTiming(options_.stage_timing);
    fs::create_directories(Path("ref_cur_combine"));
    for (const auto& image : debug) {
      WriteImageFile(Path("ref_cur_combine") / image.name, image.image);
    }
    LogStageTiming("export_debug_images", start);
  }
}

void LivoExporter::WriteColmap(const ProductJob& job) {
  cv::Mat image;
  if (job.undistort_colmap) {
    static_cast<PinholeCamera*>(colmap_camera_.get())
        ->UndistortImage(job.color_image, &image);
  }
  std::ostringstream name;
  name << std::setw(5) << std::setfill('0') << colmap_count_ << ".png";
  WriteImageFile(Path("Colmap/images") / name.str(), image);
  const Eigen::Quaterniond orientation(job.camera_from_world.rotation);
  const auto& translation = job.camera_from_world.translation;
  colmap_poses_.stream << colmap_count_ << " " << std::fixed
                       << std::setprecision(6) << orientation.w() << " "
                       << orientation.x() << " " << orientation.y() << " "
                       << orientation.z() << " " << translation.x() << " "
                       << translation.y() << " " << translation.z() << " 1 "
                       << name.str() << std::endl
                       << "0.0 0.0 -1" << std::endl;
  Check(colmap_poses_);
  ++colmap_count_;
}

void LivoExporter::WritePcd(const ProductJob& job) {
  if (options_.pcd_type == 0) {
    if (job.colored_cloud) {
      *colored_ += *job.colored_cloud;
    } else {
      plain_ += *job.cloud;
    }
  } else {
    PointCloud body(job.cloud->size(), 1);
    const auto& extrinsics = options_.calibration.imu_from_lidar;
    for (std::size_t i = 0; i < body.size(); ++i) {
      const auto& point = job.cloud->points[i];
      const Eigen::Vector3d position =
          extrinsics.rotation * Eigen::Vector3d(point.x, point.y, point.z) +
          extrinsics.translation;
      body[i].x = position.x();
      body[i].y = position.y();
      body[i].z = position.z();
      body[i].intensity = point.intensity;
    }
    plain_ += body;
  }
  if (!job.visual && (options_.pcd_interval > 0 || options_.pcd_type == 1)) {
    ++scan_count_;
  }
  const int interval = options_.pcd_type == 1 ? 1 : options_.pcd_interval;
  if ((!colored_->empty() || !plain_.empty()) && interval > 0 &&
      scan_count_ >= interval) {
    const auto path = Path("pcd") / (Timestamp(job.timestamp) + ".pcd");
    if (!colored_->empty()) {
      WriteCloud(path, *colored_);
      ColoredCloud().swap(*colored_);
    }
    if (!plain_.empty()) {
      WriteCloud(path, plain_);
      PointCloud().swap(plain_);
    }
    scan_count_ = 0;
  }
  if (!job.visual) {
    WritePose(lidar_poses_.stream, job.timestamp, job.odom_from_imu, true);
    Check(lidar_poses_);
  }
}

void LivoExporter::FinishAccumulatedCloud() {
  if (!product_write_failed_ && options_.pcd && options_.pcd_type == 0 &&
      options_.pcd_interval < 0 && (!colored_->empty() || !plain_.empty())) {
    const auto start = StartTiming(options_.stage_timing);
    WriteAccumulatedCloud();
    LogStageTiming("export_pcd_finish", start);
  }
}

void LivoExporter::Finish() {
  if (failed_) {
    throw std::runtime_error("Output writer previously failed: " +
                             options_.directory.string());
  }
  if (closed_) return;
  closed_ = true;
  const auto finish_product = [this](const auto& finish) {
    try {
      finish();
    } catch (const std::exception& error) {
      if (!options_.async_products) throw;
      RecordProductError(error.what());
    }
  };
  const auto close_diagnostics = [this] {
    for (auto* stream : {&pre_, &out_, &trajectory_, &imu_}) Close(stream);
  };
  try {
    JoinProductWriter(/*discard_pending=*/false);
    finish_product([this] { FinishAccumulatedCloud(); });
    if (!options_.async_products) close_diagnostics();
    for (auto* stream :
         {&lidar_poses_, &image_poses_, &points_, &colmap_poses_}) {
      finish_product([stream] { Close(stream); });
    }
    if (options_.async_products) {
      WriteProductStatus(product_error_.empty() ? "complete" : "incomplete");
      close_diagnostics();
    }
  } catch (const std::exception& error) {
    failed_ = true;
    throw std::runtime_error(options_.directory.string() + ": " + error.what());
  }
}

void LivoExporter::WriteAccumulatedCloud() {
  const auto raw = Path("pcd/all_raw_points.pcd");
  if (options_.mode != FrontendMode::kLidarInertialVisual) {
    WriteCloud(raw, plain_);
    return;
  }
  ColoredCloud downsampled;
  pcl::VoxelGrid<pcl::PointXYZRGB> filter;
  filter.setInputCloud(colored_);
  filter.setLeafSize(options_.voxel_size, options_.voxel_size,
                     options_.voxel_size);
  filter.filter(downsampled);
  WriteCloud(raw, *colored_);
  WriteCloud(Path("pcd/all_downsampled_points.pcd"), downsampled);
  if (!options_.colmap) return;
  points_.stream << "# 3D point list with one line of data per point\n"
                 << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
  Check(points_);
  for (std::size_t i = 0; i < downsampled.size(); ++i) {
    const auto& point = downsampled[i];
    points_.stream << i << " " << std::fixed << std::setprecision(6) << point.x
                   << " " << point.y << " " << point.z << " "
                   << static_cast<int>(point.r) << " "
                   << static_cast<int>(point.g) << " "
                   << static_cast<int>(point.b) << " 0" << std::endl;
    Check(points_);
  }
}

LivoExporter::~LivoExporter() {
  JoinProductWriter(/*discard_pending=*/true);
}

}  // namespace livo_atlas
