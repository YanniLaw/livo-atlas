find_package(GTSAM 4.2 CONFIG REQUIRED)

livo_atlas_library(optimization src/optimization/optimizer.cc
  src/optimization/pose_graph.cc)
# Keep the solver library filename used by existing binaries and catkin.
set_target_properties(livo_atlas_optimization PROPERTIES OUTPUT_NAME livo_atlas_backend)
target_include_directories(livo_atlas_optimization PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_optimization PUBLIC livo_atlas_keyframes PRIVATE gtsam)

install(TARGETS livo_atlas_optimization EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
