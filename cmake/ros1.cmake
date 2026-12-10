add_message_files(FILES TrajectoryKeyframe.msg KeyframeTrajectory.msg
  GeometryMapSource.msg GeometryMapParameters.msg GeometryMap.msg
  SubmapEntry.msg SubmapList.msg
  GaussianRenderSource.msg GaussianRenderFrame.msg
  GaussianViewRequest.msg GaussianView.msg GaussianViewExpiry.msg)
add_service_files(FILES SubmapQuery.srv)
generate_messages(DEPENDENCIES std_msgs geometry_msgs sensor_msgs)

set(livo_atlas_runtime_libraries ${CMAKE_THREAD_LIBS_INIT})
if(LIVO_ATLAS_OPENMP_AVAILABLE)
  list(APPEND livo_atlas_runtime_libraries ${OpenMP_CXX_LIBRARIES})
endif()
# External catkin projects receive library files, not the original targets.
# Keep dependents before dependencies for static linking as well.
set(livo_atlas_libraries livo_atlas_core livo_atlas_pose_graph
  livo_atlas_loop_admission livo_atlas_loop_closure livo_atlas_optimization
  livo_atlas_frontend
  livo_atlas_colorizer livo_atlas_io livo_atlas_geometry livo_atlas_keyframes
  livo_atlas_vio livo_atlas_lio livo_atlas_imu livo_atlas_synchronization
  livo_atlas_preprocess livo_atlas_camera livo_atlas_calibration livo_atlas_timing)
if(TARGET livo_atlas_online_gaussian)
  list(PREPEND livo_atlas_libraries livo_atlas_online_gaussian)
endif()
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${livo_atlas_libraries} ${livo_atlas_runtime_libraries}
  CATKIN_DEPENDS diagnostic_msgs geometry_msgs nav_msgs sensor_msgs roscpp rospy std_msgs
    pcl_ros tf message_runtime cv_bridge image_transport visualization_msgs
  DEPENDS PCL OpenCV Sophus
  CFG_EXTRAS catkin_logging.cmake catkin_loop_closure.cmake catkin_optimization.cmake)
install(FILES cmake/glog_target.cmake
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/cmake)

add_library(livo_atlas_ros1_conversions src/ros1/measurement_conversions.cc)
target_include_directories(livo_atlas_ros1_conversions PUBLIC ${catkin_INCLUDE_DIRS})
target_link_libraries(livo_atlas_ros1_conversions PUBLIC livo_atlas::core
  ${catkin_LIBRARIES})
add_library(livo_atlas_ros1_node src/ros1/livo_node.cc src/ros1/livo_config.cc
  src/ros_common/processing.cc src/ros_common/submap_queries.cc
  src/ros1/livo_publisher.cc src/ros1/keyframe_trajectory_publisher.cc
  src/ros1/geometry_map_publisher.cc src/ros1/submap_publisher.cc)
if(TARGET livo_atlas_online_gaussian)
  target_sources(livo_atlas_ros1_node PRIVATE src/ros1/gaussian_render_publisher.cc)
  target_link_libraries(livo_atlas_ros1_node PUBLIC livo_atlas_online_gaussian)
endif()
add_dependencies(livo_atlas_ros1_node ${PROJECT_NAME}_generate_messages_cpp)
target_include_directories(livo_atlas_ros1_node PUBLIC
  $<BUILD_INTERFACE:${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_INCLUDE_DESTINATION}>)
target_link_libraries(livo_atlas_ros1_node PUBLIC livo_atlas::core livo_atlas_ros1_conversions)
set_target_properties(livo_atlas_ros1_node livo_atlas_ros1_conversions PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
if(UNIX AND NOT APPLE)
  set_target_properties(livo_atlas_ros1_node livo_atlas_ros1_conversions PROPERTIES INSTALL_RPATH "$ORIGIN")
endif()
install(TARGETS livo_atlas_ros1_node livo_atlas_ros1_conversions
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY include/livo_atlas/ros1
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}/livo_atlas)
install(FILES include/livo_atlas/ros_common/submap_queries.h
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}/livo_atlas/ros_common)
install(DIRECTORY include/livox_ros_driver
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
