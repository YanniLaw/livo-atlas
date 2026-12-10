if(TARGET glog::glog)
  return()
endif()

find_package(glog CONFIG QUIET)
if(NOT TARGET glog::glog)
  # Ubuntu 20.04 ships libglog.pc without a CMake package configuration.
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIVO_ATLAS_GLOG REQUIRED IMPORTED_TARGET libglog)
  add_library(glog::glog INTERFACE IMPORTED)
  target_link_libraries(glog::glog INTERFACE PkgConfig::LIVO_ATLAS_GLOG)
  set(glog_VERSION "${LIVO_ATLAS_GLOG_VERSION}")
endif()
