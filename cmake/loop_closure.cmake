livo_atlas_library(loop_closure src/loop_closure/loop_search.cc
  src/loop_closure/loop_registration.cc src/loop_closure/loop_quality.cc)
target_include_directories(livo_atlas_loop_closure PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_loop_closure PUBLIC livo_atlas_geometry
  PRIVATE pcl_registration pcl_kdtree)
install(TARGETS livo_atlas_loop_closure EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
