find_package(GTSAM 4.2 CONFIG REQUIRED)

livo_atlas_library(optimization src/optimization/optimizer.cc)
target_link_libraries(livo_atlas_optimization PUBLIC livo_atlas_keyframes PRIVATE gtsam)

install(TARGETS livo_atlas_optimization EXPORT livo_atlasTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
