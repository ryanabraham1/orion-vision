# Orion Vision — AprilTag detector (orion_detect / orion::detect).
#
# Configures standalone (cmake -S detector -B build/detector-host) or from the top level
# (add_subdirectory(detector)). Host and -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-zig.cmake.
# The library has no OpenCV dependency.
cmake_minimum_required(VERSION 3.22)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(orion-detector VERSION 0.5.0 LANGUAGES C CXX)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
  endif()
  set(_hd_standalone ON)
  # Same dependency prefix logic as the top level (only tools/tests use these deps).
  if(NOT ORION_DEPS_DIR)
    if(CMAKE_CROSSCOMPILING)
      set(ORION_DEPS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.deps/aarch64")
    else()
      set(ORION_DEPS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.deps/host")
    endif()
  endif()
  list(PREPEND CMAKE_PREFIX_PATH "${ORION_DEPS_DIR}")
  if(CMAKE_CROSSCOMPILING)
    list(APPEND CMAKE_FIND_ROOT_PATH "${ORION_DEPS_DIR}")
  endif()
else()
  set(_hd_standalone OFF)
endif()

if(DEFINED ORION_BUILD_TESTS)
  set(_hd_tests_default ${ORION_BUILD_TESTS})
else()
  set(_hd_tests_default ON)
endif()
option(ORION_DETECTOR_TESTS "Build detector tests, tools and benchmark" ${_hd_tests_default})
option(ORION_DETECTOR_FAST "Build the optimised detector backend (OFF = reference backend only)" ON)
set(ORION_DETECTOR_DEFAULT_BACKEND "fast" CACHE STRING
    "Backend used when DetectorConfig::backend == Default: fast | reference")
set_property(CACHE ORION_DETECTOR_DEFAULT_BACKEND PROPERTY STRINGS fast reference)
option(ORION_DETECTOR_SANITIZE "Build detector + tests with ASan/UBSan" OFF)
option(ORION_DETECTOR_TSAN "Build detector + tests with ThreadSanitizer" OFF)
set(ORION_DETECTOR_ROBUST_SCALE "1" CACHE STRING
    "Iteration scale for the robustness suite (ctest -L robustness); sanitizer builds use less")
option(ORION_DETECTOR_FORCE_SCALAR "Disable SIMD kernels (scalar reference paths only)" OFF)

if(_hd_standalone AND ORION_DETECTOR_TESTS)
  enable_testing()
endif()

find_package(Threads REQUIRED)

# Cross-platform bit-exactness: results must not depend on the compiler's choice to fuse a*b+c
# into an FMA. gcc contracts by default (-ffp-contract=fast in GNU mode) and fuses on aarch64
# and on x86 with -mfma; clang contracts within expressions. Upstream AprilTag (reference
# backend), the fast backend and the synthetic renderer all build without contraction, so
# x86-64, aarch64, gcc and clang give the same detections (tests/test_xarch_consistency.cpp).
# Libm is not used in any result-affecting path of the fast backend or the renderer
# (src/detmath.h); the reference backend still calls libm as upstream does.
add_compile_options($<$<COMPILE_LANGUAGE:C,CXX>:-ffp-contract=off>)

if(ORION_DETECTOR_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined)
  add_link_options(-fsanitize=address,undefined)
endif()
if(ORION_DETECTOR_TSAN)
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  add_link_options(-fsanitize=thread)
endif()

# Host x86-64: compile the AVX2 kernels in their own translation unit with target attributes and
# dispatch at runtime, so the library still runs on any x86-64.
set(_hd_arch "other")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
  set(_hd_arch "x86")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
  set(_hd_arch "arm64")
endif()

# ---------------------------------------------------------------------------------------------
# Upstream AprilTag (BSD-2), the reference backend / accuracy oracle. Built unmodified.
set(_at "${CMAKE_CURRENT_SOURCE_DIR}/third_party/apriltag")
add_library(orion_apriltag_upstream STATIC
  ${_at}/apriltag.c
  ${_at}/apriltag_quad_thresh.c
  ${_at}/tag36h11.c
  ${_at}/tag16h5.c
  ${_at}/tag25h9.c
  ${_at}/common/g2d.c
  ${_at}/common/getopt.c
  ${_at}/common/homography.c
  ${_at}/common/image_u8.c
  ${_at}/common/image_u8_parallel.c
  ${_at}/common/image_u8x3.c
  ${_at}/common/image_u8x4.c
  ${_at}/common/matd.c
  ${_at}/common/pam.c
  ${_at}/common/pjpeg.c
  ${_at}/common/pjpeg-idct.c
  ${_at}/common/pnm.c
  ${_at}/common/pthreads_cross.c
  ${_at}/common/string_util.c
  ${_at}/common/svd22.c
  ${_at}/common/time_util.c
  ${_at}/common/unionfind.c
  ${_at}/common/workerpool.c
  ${_at}/common/zarray.c
  ${_at}/common/zhash.c
  ${_at}/common/zmaxheap.c
  src/portable_libm/upstream_libm.cpp)
# Quote-only include path (-iquote), not -I: the upstream tree has a file named VERSION, which on a
# case-insensitive filesystem (macOS) would satisfy `#include <version>` from the C++ standard
# library and break every C++ file that includes a standard header. Everything that includes
# upstream headers uses the "..." form.
target_compile_options(orion_apriltag_upstream PUBLIC "-iquote${_at}")
# Upstream sources are unmodified; their result-affecting libm calls are redirected to the
# portable implementations (src/portable_libm/upstream_libm.h) so the reference is the same on
# every platform.
target_compile_options(orion_apriltag_upstream PRIVATE
  $<$<COMPILE_LANGUAGE:C>:-include${CMAKE_CURRENT_SOURCE_DIR}/src/portable_libm/upstream_libm.h>)
set_target_properties(orion_apriltag_upstream PROPERTIES C_STANDARD 99 C_EXTENSIONS ON)
target_compile_options(orion_apriltag_upstream PRIVATE -w)
target_compile_definitions(orion_apriltag_upstream PRIVATE _GNU_SOURCE)
target_link_libraries(orion_apriltag_upstream PUBLIC Threads::Threads m)

# ---------------------------------------------------------------------------------------------
set(_hd_src
  src/detector.cpp
  src/tracking.cpp
  src/reference_backend.cpp
  src/tag_family.cpp
  src/common.cpp)
if(ORION_DETECTOR_FAST)
  list(APPEND _hd_src
    src/fast/fast_backend.cpp
    src/fast/threshold.cpp
    src/fast/segment.cpp
    src/fast/quad_fit.cpp
    src/fast/refine_decode.cpp
    src/fast/subpixel.cpp
    src/fast/pattern_fit.cpp
    src/fast/blur_fit.cpp
    src/fast/dark_quads.cpp
    src/fast/thread_pool.cpp
    src/fast/kernels_scalar.cpp)
  if(_hd_arch STREQUAL "x86" AND NOT ORION_DETECTOR_FORCE_SCALAR)
    list(APPEND _hd_src src/fast/kernels_avx2.cpp)
    set_source_files_properties(src/fast/kernels_avx2.cpp PROPERTIES COMPILE_OPTIONS "-mavx2;-mbmi;-mbmi2;-mpopcnt")
  endif()
  if(_hd_arch STREQUAL "arm64" AND NOT ORION_DETECTOR_FORCE_SCALAR)
    list(APPEND _hd_src src/fast/kernels_neon.cpp)
  endif()
endif()

add_library(orion_detect STATIC ${_hd_src})
add_library(orion::detect ALIAS orion_detect)
target_include_directories(orion_detect
  PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(orion_detect PUBLIC cxx_std_20)
target_compile_options(orion_detect PRIVATE -Wall -Wextra -fno-math-errno)
target_link_libraries(orion_detect PRIVATE orion_apriltag_upstream PUBLIC Threads::Threads)
if(ORION_DETECTOR_FAST)
  target_compile_definitions(orion_detect PRIVATE ORION_DETECTOR_HAVE_FAST=1)
endif()
if(ORION_DETECTOR_DEFAULT_BACKEND STREQUAL "reference" OR NOT ORION_DETECTOR_FAST)
  target_compile_definitions(orion_detect PRIVATE ORION_DETECTOR_DEFAULT_REFERENCE=1)
endif()
if(ORION_DETECTOR_FORCE_SCALAR)
  target_compile_definitions(orion_detect PRIVATE ORION_DETECTOR_FORCE_SCALAR=1)
endif()
if(_hd_arch STREQUAL "x86" AND NOT ORION_DETECTOR_FORCE_SCALAR)
  target_compile_definitions(orion_detect PRIVATE ORION_HAVE_AVX2_KERNELS=1)
endif()
if(_hd_arch STREQUAL "arm64" AND NOT ORION_DETECTOR_FORCE_SCALAR)
  target_compile_definitions(orion_detect PRIVATE ORION_HAVE_NEON_KERNELS=1)
endif()

# ---------------------------------------------------------------------------------------------
if(ORION_DETECTOR_TESTS)
  add_subdirectory(tests)
  add_subdirectory(tools)
endif()
