cmake_minimum_required(VERSION 3.22)
project(orion-vision VERSION 0.3.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(ORION_BUILD_DETECTOR "Build the AprilTag detector library" ON)
option(ORION_BUILD_CALIB    "Build the camera calibration library (needs OpenCV)" ON)
option(ORION_BUILD_DAEMON   "Build the oriond vision daemon (needs OpenCV, libjpeg-turbo)" ON)
option(ORION_BUILD_NPU      "Build the NPU worker process orion-npu (host builds; see npu/CMakeLists.txt)" ON)
option(ORION_BUILD_TESTS    "Build tests and benchmarks" ON)

# Prebuilt third-party deps produced by scripts/bootstrap-deps.sh live in .deps/<triple>/.
if(NOT ORION_DEPS_DIR)
  if(CMAKE_CROSSCOMPILING)
    set(ORION_DEPS_DIR "${CMAKE_SOURCE_DIR}/.deps/aarch64")
  else()
    set(ORION_DEPS_DIR "${CMAKE_SOURCE_DIR}/.deps/host")
  endif()
endif()
list(PREPEND CMAKE_PREFIX_PATH "${ORION_DEPS_DIR}")
if(CMAKE_CROSSCOMPILING)
  list(APPEND CMAKE_FIND_ROOT_PATH "${ORION_DEPS_DIR}")
endif()

if(ORION_BUILD_TESTS)
  enable_testing()
endif()

# orion-npu loads Rockchip's glibc runtime library, so its Orange Pi build targets glibc and is
# configured on its own by scripts/package.sh; the cross build of this tree is static musl. On the
# host it is built here, with the mock runtime the daemon's tests use.
if(ORION_BUILD_NPU AND NOT CMAKE_CROSSCOMPILING AND EXISTS "${CMAKE_SOURCE_DIR}/npu/CMakeLists.txt")
  add_subdirectory(npu)
endif()

# Each component is owned by one agent and must configure cleanly on its own.
foreach(_c detector calib daemon)
  string(TOUPPER ${_c} _C)
  if(ORION_BUILD_${_C} AND EXISTS "${CMAKE_SOURCE_DIR}/${_c}/CMakeLists.txt")
    add_subdirectory(${_c})
  endif()
endforeach()
