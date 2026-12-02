#ifndef LIVO_ATLAS_IO_LIVO_EXPORTER_H_
#define LIVO_ATLAS_IO_LIVO_EXPORTER_H_

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core/mat.hpp>

#include "livo_atlas/frontend/calibration.h"
#include "livo_atlas/frontend/diagnostics.h"
#include "livo_atlas/frontend/frontend_result.h"
#include "livo_atlas/frontend/synchronized_measurements.h"
#include "livo_atlas/sensor/extrinsics.h"
#include "livo_atlas/sensor/point_types.h"

namespace livo_atlas {

class Camera;

struct ExportOptions {
  std::filesystem::path directory;
  std::string sequence_name = "01";
  FrontendMode mode = FrontendMode::kLidarInertialVisual;
  Calibration calibration;
  bool trajectory = false;
  bool pcd = false;
  bool images = false;
  bool colmap = false;
  int pcd_interval = -1;
  int image_interval = 1;
  int pcd_type = 0;
  double voxel_size = 0.5;
  bool async_products = false;
  int max_pending_product_mib = 64;
  bool stage_timing = false;
};

// Validates all options without touching the filesystem. Throws on error.
void ValidateExportOptions(const ExportOptions& options);

class LivoExporter {
 public:
  explicit LivoExporter(const ExportOptions& options);
  ~LivoExporter();
  LivoExporter(const LivoExporter&) = delete;
  LivoExporter& operator=(const LivoExporter&) = delete;

  // Called by the same owner as Finish(). Product snapshots own their data.
  void Write(const FrontendResult& result,
             const ColoredCloud::ConstPtr& colored_cloud);
  // Drains pending products. Asynchronous product errors are logged separately.
  void Finish();

 private:
  // Keep the path with each stream so write and close errors identify it.
  struct TextFile {
    std::filesystem::path path;
    std::ofstream stream;
  };

  struct ProductJob {
    double timestamp = 0.0;
    RigidTransform odom_from_imu;
    RigidTransform camera_from_world;
    bool visual = false;
    bool write_colmap = false;
    bool undistort_colmap = false;
    bool write_image = false;
    bool write_pcd = false;
    cv::Mat color_image;
    PointCloud::ConstPtr cloud;
    ColoredCloud::ConstPtr colored_cloud;
    std::vector<DebugImage> debug_images;
    std::size_t bytes = 0;
  };

  static void Check(const TextFile& file);
  static void Open(const std::filesystem::path& path, TextFile* file);
  static void Close(TextFile* file);

  std::filesystem::path Path(const std::filesystem::path& relative) const;
  void InitializeProducts();
  void InitializeColmap();
  void ExportProducts(const FrontendResult& result,
                      const ColoredCloud::ConstPtr& colored_cloud);
  void SubmitProducts(ProductJob job, const std::vector<DebugImage>& debug);
  void RunProductWriter();
  void JoinProductWriter(bool discard_pending);
  void RecordProductError(const std::string& reason);
  void WriteProductStatus(const char* status) const;
  void WriteProducts(const ProductJob& job,
                     const std::vector<DebugImage>& debug);
  void WriteColmap(const ProductJob& job);
  void WritePcd(const ProductJob& job);
  void FinishAccumulatedCloud();
  void WriteAccumulatedCloud();

  ExportOptions options_;
  std::unique_ptr<Camera> colmap_camera_;
  TextFile pre_;
  TextFile out_;
  TextFile trajectory_;
  TextFile imu_;
  TextFile lidar_poses_;
  TextFile image_poses_;
  TextFile points_;
  TextFile colmap_poses_;
  ColoredCloud::Ptr colored_{new ColoredCloud};
  PointCloud plain_;
  int scan_count_ = 0;
  int image_count_ = 0;
  int colmap_count_ = 1;
  bool closed_ = false;
  bool failed_ = false;

  // The budget stays charged while a popped job is being written.
  std::mutex product_mutex_;
  std::condition_variable product_ready_;
  std::deque<ProductJob> product_queue_;
  std::thread product_thread_;
  std::size_t pending_bytes_ = 0;
  std::size_t peak_pending_bytes_ = 0;
  std::size_t submitted_jobs_ = 0;
  std::size_t written_jobs_ = 0;
  bool product_queue_closed_ = false;
  bool product_write_failed_ = false;
  std::string product_error_;
};

}  // namespace livo_atlas

#endif  // LIVO_ATLAS_IO_LIVO_EXPORTER_H_
