find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io registration kdtree)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d imgcodecs)
find_package(Sophus REQUIRED)
find_package(Threads REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/glog_target.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/sophus_target.cmake)
string(TOUPPER "${LIVO_ATLAS_USE_OPENMP}" livo_atlas_openmp_mode)
# Accept values used by older boolean caches and existing build scripts.
if(livo_atlas_openmp_mode MATCHES "^(1|TRUE|YES|Y)$")
  set(livo_atlas_openmp_mode ON)
elseif(livo_atlas_openmp_mode MATCHES "^(0|FALSE|NO|N)$")
  set(livo_atlas_openmp_mode OFF)
endif()
if(NOT livo_atlas_openmp_mode MATCHES "^(AUTO|ON|OFF)$")
  message(FATAL_ERROR "LIVO_ATLAS_USE_OPENMP must be AUTO, ON or OFF")
endif()
set(LIVO_ATLAS_OPENMP_AVAILABLE FALSE)
if(livo_atlas_openmp_mode STREQUAL "ON")
  find_package(OpenMP REQUIRED COMPONENTS CXX)
  set(LIVO_ATLAS_OPENMP_AVAILABLE TRUE)
elseif(livo_atlas_openmp_mode STREQUAL "AUTO")
  find_package(OpenMP QUIET COMPONENTS CXX)
  if(OpenMP_CXX_FOUND)
    set(LIVO_ATLAS_OPENMP_AVAILABLE TRUE)
  endif()
endif()
message(STATUS "livo-atlas OpenMP: ${livo_atlas_openmp_mode}, "
  "available=${LIVO_ATLAS_OPENMP_AVAILABLE}")

add_library(livo_atlas_build_options INTERFACE)
target_compile_features(livo_atlas_build_options INTERFACE cxx_std_17)
if(LIVO_ATLAS_SANITIZERS STREQUAL "address,undefined")
  # ASan changes Eigen's default allocator selection. Match the ordinary
  # toolchain ABI used by prebuilt PCL, and export it to SDK consumers.
  include(CheckCXXSourceCompiles)
  include(CMakePushCheckState)
  cmake_push_check_state(RESET)
  set(CMAKE_REQUIRED_LIBRARIES Eigen3::Eigen)
  check_cxx_source_compiles("
    #include <Eigen/Core>
    static_assert(EIGEN_MALLOC_ALREADY_ALIGNED, \"unaligned system malloc\");
    int main() { return 0; }
  " LIVO_ATLAS_EIGEN_SYSTEM_MALLOC_ALIGNED)
  cmake_pop_check_state()
  if(LIVO_ATLAS_EIGEN_SYSTEM_MALLOC_ALIGNED)
    target_compile_definitions(livo_atlas_build_options INTERFACE
      EIGEN_MALLOC_ALREADY_ALIGNED=1)
  endif()
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(livo_atlas_build_options INTERFACE -fexceptions)
  if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64|ARM|AARCH64)")
    target_compile_options(livo_atlas_build_options INTERFACE
      $<$<CONFIG:Release>:-funroll-loops>)
  endif()
endif()
target_link_libraries(livo_atlas_build_options INTERFACE Threads::Threads glog::glog)

function(livo_atlas_library name)
  add_library(livo_atlas_${name} ${ARGN})
  set_target_properties(livo_atlas_${name} PROPERTIES
    EXPORT_NAME ${name} INSTALL_RPATH_USE_LINK_PATH TRUE)
  if(UNIX AND NOT APPLE)
    set_target_properties(livo_atlas_${name} PROPERTIES INSTALL_RPATH "$ORIGIN")
  elseif(APPLE)
    set_target_properties(livo_atlas_${name} PROPERTIES INSTALL_RPATH "@loader_path")
  endif()
  add_library(livo_atlas::${name} ALIAS livo_atlas_${name})
  target_include_directories(livo_atlas_${name} PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
  target_link_libraries(livo_atlas_${name} PUBLIC livo_atlas_build_options)
  if(NOT name STREQUAL "timing")
    target_link_libraries(livo_atlas_${name} PUBLIC livo_atlas_timing)
  endif()
endfunction()

livo_atlas_library(timing src/common/timing.cc)

livo_atlas_library(calibration src/sensor/extrinsics.cc src/camera/camera_config.cc)
target_link_libraries(livo_atlas_calibration PUBLIC Eigen3::Eigen)
livo_atlas_library(keyframes src/mapping/keyframe.cc src/mapping/keyframe_selector.cc
  src/mapping/submap.cc src/mapping/online_submap.cc src/mapping/pose_snapshot.cc
  src/mapping/submap_pose_change.cc src/mapping/map_correction.cc
  src/mapping/trajectory_snapshot.cc)
target_link_libraries(livo_atlas_keyframes PUBLIC livo_atlas_calibration pcl_common opencv_core)
livo_atlas_library(geometry src/mapping/geometry_submap.cc src/mapping/geometry_mapper.cc
  src/mapping/geometry_map_sampling.cc src/mapping/geometry_map_builder.cc)
target_link_libraries(livo_atlas_geometry PUBLIC livo_atlas_keyframes Eigen3::Eigen pcl_common)
livo_atlas_library(camera src/camera/camera.cc src/camera/camera_factory.cc
  src/camera/pinhole_camera.cc src/camera/equidistant_camera.cc src/image/image_ops.cc)
target_link_libraries(livo_atlas_camera PUBLIC livo_atlas_calibration
  opencv_core opencv_imgproc opencv_calib3d)
livo_atlas_library(synchronization src/sensor/synchronizer.cc)
target_link_libraries(livo_atlas_synchronization PUBLIC Eigen3::Eigen pcl_common opencv_core)
livo_atlas_library(preprocess src/sensor/lidar_preprocessor.cc)
target_link_libraries(livo_atlas_preprocess PUBLIC Eigen3::Eigen pcl_common)
livo_atlas_library(imu src/frontend/imu/imu_processor.cc)
target_link_libraries(livo_atlas_imu PUBLIC Eigen3::Eigen pcl_common opencv_core Sophus::Sophus)
livo_atlas_library(lio src/mapping/voxel_map.cc)
target_link_libraries(livo_atlas_lio PUBLIC Eigen3::Eigen pcl_filters opencv_core Sophus::Sophus)
livo_atlas_library(vio src/frontend/vision/vio.cc src/frontend/vision/frame.cc
  src/frontend/vision/image_options.cc
  src/mapping/visual_point.cc)
target_link_libraries(livo_atlas_vio PUBLIC livo_atlas_camera livo_atlas_lio
  pcl_filters opencv_imgproc Sophus::Sophus)
if(LIVO_ATLAS_OPENMP_AVAILABLE)
  foreach(target livo_atlas_lio livo_atlas_vio)
    target_link_libraries(${target} PUBLIC OpenMP::OpenMP_CXX)
    target_compile_definitions(${target} PRIVATE LIVO_ATLAS_HAS_OPENMP)
  endforeach()
endif()
livo_atlas_library(frontend src/frontend/frontend.cc
  src/frontend/imu/imu_propagation.cc)
target_link_libraries(livo_atlas_frontend PUBLIC livo_atlas_calibration
  livo_atlas_vio livo_atlas_lio livo_atlas_imu pcl_filters)
if(LIVO_ATLAS_OPENMP_AVAILABLE)
  target_compile_definitions(livo_atlas_frontend PRIVATE LIVO_ATLAS_HAS_OPENMP)
endif()
livo_atlas_library(colorizer src/mapping/cloud_colorizer.cc)
target_link_libraries(livo_atlas_colorizer PUBLIC livo_atlas_camera pcl_common)
livo_atlas_library(io
  src/io/livo_exporter.cc src/io/keyframe_store.cc src/io/submap_store.cc
  src/io/online_submap_store.cc src/io/dataset_metadata.cc
  src/io/colmap_camera.cc src/io/colmap_exporter.cc
  src/io/geometry_exporter.cc src/io/image_writer.cc
  src/io/reconstruction_view.cc)
target_link_libraries(livo_atlas_io PUBLIC livo_atlas_geometry livo_atlas_keyframes livo_atlas_camera Eigen3::Eigen
  pcl_io pcl_filters opencv_core opencv_imgcodecs)
livo_atlas_library(core src/core/livo_system.cc src/sensor/sensor_dispatcher.cc
  src/core/map_view.cc
  src/core/loop_closure_options.cc
  src/core/system_options.cc src/core/livo_config.cc src/core/map_publisher_options.cc
  src/core/keyframe_trajectory_worker.cc src/core/geometry_map_worker.cc
  src/core/online_gaussian_options.cc src/core/gaussian_render_options.cc)
target_link_libraries(livo_atlas_core PUBLIC livo_atlas_frontend
  livo_atlas_synchronization livo_atlas_preprocess livo_atlas_colorizer livo_atlas_io livo_atlas_keyframes)

add_library(livo_atlas_geometry_benchmark STATIC tools/geometry_benchmark.cc)
target_link_libraries(livo_atlas_geometry_benchmark PRIVATE
  livo_atlas::io livo_atlas::geometry)

foreach(tool inspect_keyframes inspect_submaps export_colmap export_geometry
    benchmark_geometry)
  set(livo_atlas_tool livo_atlas_${tool})
  add_executable(${livo_atlas_tool} tools/${tool}.cc)
  target_link_libraries(${livo_atlas_tool} PRIVATE livo_atlas::io)
  set_target_properties(${livo_atlas_tool} PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  if(UNIX AND NOT APPLE)
    set_target_properties(${livo_atlas_tool} PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
  elseif(APPLE)
    set_target_properties(${livo_atlas_tool} PROPERTIES INSTALL_RPATH "@loader_path/../${CMAKE_INSTALL_LIBDIR}")
  endif()
  install(TARGETS ${livo_atlas_tool} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endforeach()
target_link_libraries(livo_atlas_benchmark_geometry PRIVATE
  livo_atlas_geometry_benchmark)

install(TARGETS livo_atlas_build_options livo_atlas_timing livo_atlas_calibration livo_atlas_camera livo_atlas_keyframes livo_atlas_geometry
  livo_atlas_synchronization livo_atlas_preprocess livo_atlas_imu livo_atlas_lio
  livo_atlas_vio livo_atlas_frontend livo_atlas_colorizer livo_atlas_io livo_atlas_core
  EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
include(${CMAKE_CURRENT_LIST_DIR}/public_headers.cmake)
foreach(header IN LISTS livo_atlas_public_headers)
  get_filename_component(directory "${header}" DIRECTORY)
  install(FILES "include/livo_atlas/${header}"
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/livo_atlas/${directory}")
endforeach()
install(FILES docs/LICENSE.cartographer
  DESTINATION ${CMAKE_INSTALL_DATADIR}/livo_atlas/licenses/cartographer
  RENAME LICENSE)

if(LIVO_ATLAS_ROS_VERSION STREQUAL "0")
  include(CMakePackageConfigHelpers)
  set(livo_atlas_config_dir ${CMAKE_INSTALL_LIBDIR}/cmake/livo_atlas)
  set(LIVO_ATLAS_CONFIG_OPENMP FALSE)
  if(LIVO_ATLAS_OPENMP_AVAILABLE)
    set(LIVO_ATLAS_CONFIG_OPENMP TRUE)
  endif()
  configure_package_config_file(cmake/livo_atlasConfig.cmake.in
    ${PROJECT_BINARY_DIR}/livo_atlasConfig.cmake
    INSTALL_DESTINATION ${livo_atlas_config_dir})
  write_basic_package_version_file(${PROJECT_BINARY_DIR}/livo_atlasConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(EXPORT livo_atlasTargets NAMESPACE livo_atlas::
    DESTINATION ${livo_atlas_config_dir})
  install(FILES ${PROJECT_BINARY_DIR}/livo_atlasConfig.cmake
    ${PROJECT_BINARY_DIR}/livo_atlasConfigVersion.cmake cmake/sophus_target.cmake
    cmake/glog_target.cmake
    DESTINATION ${livo_atlas_config_dir})
endif()
