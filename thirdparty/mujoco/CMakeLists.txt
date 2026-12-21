include(FetchContent)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  message(FATAL_ERROR "The configured MuJoCo binary release requires Linux x86-64")
endif()
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()

set(MUJOCO_VERSION "3.7.0")
FetchContent_Declare(mujoco
  URL "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz"
  URL_HASH SHA256=f296190163faaa7424e8b9b09988b725bc67dba357e46da27ce9b0c96f3ed7f2
  TLS_VERIFY ON
  TIMEOUT 300
  INACTIVITY_TIMEOUT 30
  DOWNLOAD_DIR "${CMAKE_BINARY_DIR}/downloads")
FetchContent_MakeAvailable(mujoco)

add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${mujoco_SOURCE_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}"
  INTERFACE_INCLUDE_DIRECTORIES "${mujoco_SOURCE_DIR}/include")

# Embed the native viewer without its standalone main.cc.
find_package(glfw3 REQUIRED)
find_library(LODEPNG_LIB lodepng REQUIRED)
set(simulate_dir "${mujoco_SOURCE_DIR}/simulate")
add_library(mujoco_simulate STATIC
  "${simulate_dir}/simulate.cc"
  "${simulate_dir}/platform_ui_adapter.cc"
  "${simulate_dir}/glfw_adapter.cc"
  "${simulate_dir}/glfw_dispatch.cc")
add_library(mujoco::simulate ALIAS mujoco_simulate)
target_include_directories(mujoco_simulate SYSTEM PUBLIC "${simulate_dir}")
target_link_libraries(mujoco_simulate PUBLIC mujoco::mujoco glfw PRIVATE "${LODEPNG_LIB}")

install(IMPORTED_RUNTIME_ARTIFACTS mujoco::mujoco LIBRARY DESTINATION lib)
install(FILES "${mujoco_SOURCE_DIR}/LICENSE" "${mujoco_SOURCE_DIR}/THIRD_PARTY_NOTICES"
  DESTINATION share/${PROJECT_NAME}/licenses/mujoco)
