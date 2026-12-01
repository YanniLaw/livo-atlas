set(livo_atlas_node_target livo_atlas_ros${LIVO_ATLAS_ROS_VERSION}_node)
target_sources(${livo_atlas_node_target} PRIVATE
  src/app/livo_node.cc src/app/gaussian_mapping.cc src/app/shutdown_signal.cc
  src/ros_common/input_diagnostics.cc)
target_compile_definitions(${livo_atlas_node_target} PUBLIC
  LIVO_ATLAS_ROS_VERSION=${LIVO_ATLAS_ROS_VERSION}
  LIVO_ATLAS_HAS_LINUX_GAUSSIAN_BRIDGE=$<TARGET_EXISTS:livo_atlas_online_gaussian>)
if(TARGET livo_atlas_online_gaussian)
  target_sources(${livo_atlas_node_target} PRIVATE src/app/gaussian_view_bridge.cc)
endif()

add_executable(fastlivo_mapping src/app/livo_main.cc src/app/livo_app.cc)
target_include_directories(fastlivo_mapping PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(fastlivo_mapping PRIVATE ${livo_atlas_node_target})
if(LIVO_ATLAS_ROS_VERSION STREQUAL "1")
  add_dependencies(fastlivo_mapping ${PROJECT_NAME}_generate_messages_cpp)
  find_package(mimalloc QUIET)
  if(mimalloc_FOUND)
    target_link_libraries(fastlivo_mapping PRIVATE mimalloc)
  endif()
  set(livo_atlas_node_destination ${CATKIN_PACKAGE_BIN_DESTINATION})
else()
  set(livo_atlas_node_destination lib/${PROJECT_NAME})
endif()
set_target_properties(fastlivo_mapping PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
if(UNIX AND NOT APPLE)
  set_target_properties(fastlivo_mapping PROPERTIES INSTALL_RPATH "$ORIGIN/..")
endif()
install(TARGETS fastlivo_mapping RUNTIME DESTINATION ${livo_atlas_node_destination})
