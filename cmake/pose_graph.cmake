livo_atlas_library(pose_graph
  src/common/task.cc src/common/thread_pool.cc
  src/pose_graph/pose_graph.cc src/pose_graph/online_submap_archive.cc
  src/pose_graph/loop_commit.cc
  src/loop_closure/loop_closure.cc src/loop_closure/loop_query.cc
  src/io/loop_closure_store.cc src/io/loop_admission_io.cc
  src/io/loop_options.cc src/io/loop_diagnostics.cc)
target_link_libraries(livo_atlas_pose_graph PUBLIC livo_atlas_loop_admission livo_atlas_io)
install(TARGETS livo_atlas_pose_graph EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

target_link_libraries(livo_atlas_core PUBLIC livo_atlas_pose_graph)
