# Apply diagnostics inside this package without exporting consumer flags.
set(LIVO_ATLAS_SANITIZERS "" CACHE STRING
  "Development instrumentation: empty, address,undefined or thread")
set_property(CACHE LIVO_ATLAS_SANITIZERS PROPERTY STRINGS
  "" "address,undefined" "thread")
if(NOT LIVO_ATLAS_SANITIZERS MATCHES "^(|address,undefined|thread)$")
  message(FATAL_ERROR
    "LIVO_ATLAS_SANITIZERS must be empty, address,undefined or thread")
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
  if(LIVO_ATLAS_SANITIZERS)
    add_compile_options(-g1 -fno-omit-frame-pointer
      "-fsanitize=${LIVO_ATLAS_SANITIZERS}")
    add_link_options("-fsanitize=${LIVO_ATLAS_SANITIZERS}")
  endif()
elseif(LIVO_ATLAS_SANITIZERS)
  message(FATAL_ERROR "Sanitizer builds require GCC or Clang")
endif()
