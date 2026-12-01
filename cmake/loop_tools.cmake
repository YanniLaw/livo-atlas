# Offline verification needs only geometry and dataset I/O.
add_library(livo_atlas_loop_io STATIC src/io/loop_verifier.cc
  src/io/loop_options.cc src/io/loop_diagnostics.cc)
target_include_directories(livo_atlas_loop_io PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_loop_io PUBLIC livo_atlas_loop_closure livo_atlas_io)

add_library(livo_atlas_loop_proposer STATIC src/io/loop_proposer.cc
  src/io/loop_admission_io.cc)
target_include_directories(livo_atlas_loop_proposer PUBLIC ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_loop_proposer PUBLIC livo_atlas_loop_admission
  livo_atlas_loop_io)

add_executable(livo_atlas_verify_loops tools/verify_loops.cc)
target_link_libraries(livo_atlas_verify_loops PRIVATE livo_atlas_loop_io)
add_executable(livo_atlas_propose_loops tools/propose_loops.cc)
target_link_libraries(livo_atlas_propose_loops PRIVATE livo_atlas_loop_proposer)
add_executable(livo_atlas_check_loops tools/check_loops.cc)
target_include_directories(livo_atlas_check_loops PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(livo_atlas_check_loops PRIVATE livo_atlas_pose_graph)

foreach(tool IN ITEMS livo_atlas_check_loops livo_atlas_verify_loops livo_atlas_propose_loops)
  set_target_properties(${tool} PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  if(UNIX AND NOT APPLE)
    set_target_properties(${tool} PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
  elseif(APPLE)
    set_target_properties(${tool} PROPERTIES INSTALL_RPATH "@loader_path/../${CMAKE_INSTALL_LIBDIR}")
  endif()
  install(TARGETS ${tool} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endforeach()
