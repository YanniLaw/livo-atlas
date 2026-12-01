livo_atlas_library(loop_admission src/loop_closure/loop_admission.cc
  src/loop_closure/loop_selection.cc)
set_target_properties(livo_atlas_loop_admission PROPERTIES OUTPUT_NAME livo_atlas_loop_backend)
target_include_directories(livo_atlas_loop_admission PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_loop_admission PUBLIC livo_atlas_optimization
  livo_atlas_loop_closure)
install(TARGETS livo_atlas_loop_admission EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
