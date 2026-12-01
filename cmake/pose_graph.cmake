livo_atlas_library(pose_graph
  src/common/task.cc src/common/thread_pool.cc
  src/pose_graph/pose_graph.cc src/pose_graph/online_submap_archive.cc
  src/pose_graph/loop_commit.cc src/pose_graph/loop_worker.cc
  src/loop_closure/loop_closure.cc src/loop_closure/loop_query.cc
  src/io/loop_closure_store.cc src/io/loop_admission_io.cc
  src/io/loop_options.cc src/io/loop_diagnostics.cc)
target_include_directories(livo_atlas_pose_graph PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_pose_graph PUBLIC livo_atlas_loop_admission livo_atlas_io)
install(TARGETS livo_atlas_pose_graph EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

target_link_libraries(livo_atlas_core PUBLIC livo_atlas_pose_graph)

# Export the previous SDK target names for projects migrating their includes.
function(livo_atlas_legacy_target name target)
  add_library(livo_atlas_${name} ALIAS ${target})
  add_library(livo_atlas_compat_${name} INTERFACE)
  set_target_properties(livo_atlas_compat_${name} PROPERTIES EXPORT_NAME ${name})
  add_library(livo_atlas::${name} ALIAS livo_atlas_compat_${name})
  target_link_libraries(livo_atlas_compat_${name} INTERFACE ${target})
  install(TARGETS livo_atlas_compat_${name} EXPORT livo_atlasTargets)
endfunction()
livo_atlas_legacy_target(backend livo_atlas_optimization)
livo_atlas_legacy_target(loop_backend livo_atlas_loop_admission)
livo_atlas_legacy_target(online_backend livo_atlas_core)
