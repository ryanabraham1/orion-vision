# orion-npu — the NPU worker process oriond starts for object detection (see README.md).
#
# Builds on its own as well as from the top-level project:
#   host:        cmake -S npu -B build/npu-host -G Ninja && cmake --build build/npu-host
#   Orange Pi:   ORION_ZIG_TARGET=aarch64-linux-gnu.2.31 cmake -S npu -B build/npu-arm64 -G Ninja \
#                  -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-zig.cmake && cmake --build build/npu-arm64
# The Orange Pi build must target glibc (the vendor runtime it loads is a glibc library); the
# default static musl target of the toolchain file cannot dlopen anything.
cmake_minimum_required(VERSION 3.22)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(orion-npu LANGUAGES C)
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
  endif()
  option(ORION_BUILD_TESTS "Build the mock runtime used by tests" ON)
endif()

add_executable(orion-npu src/worker_main.c)
target_include_directories(orion-npu PRIVATE include src)
target_compile_options(orion-npu PRIVATE -Wall -Wextra)
set_target_properties(orion-npu PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS ON)
target_link_libraries(orion-npu PRIVATE ${CMAKE_DL_LIBS})
install(TARGETS orion-npu RUNTIME DESTINATION bin)

# Header shared with oriond.
add_library(orion_npu_protocol INTERFACE)
target_include_directories(orion_npu_protocol INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(ORION_BUILD_TESTS)
  # Stand-in for librknnrt.so on machines without an NPU (never shipped).
  add_library(mockrknnrt SHARED tests/mock_rknnrt.c)
  target_include_directories(mockrknnrt PRIVATE src)
  target_compile_options(mockrknnrt PRIVATE -Wall -Wextra -fvisibility=hidden)
  set_target_properties(mockrknnrt PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON C_EXTENSIONS ON)
  target_link_libraries(mockrknnrt PRIVATE m)
  # The worker's protocol, fault behaviour and shared-memory handling against the mock runtime.
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_FOUND)
    add_test(NAME npu.worker COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/worker_test.py
             --worker $<TARGET_FILE:orion-npu> --lib $<TARGET_FILE:mockrknnrt>)
    set_tests_properties(npu.worker PROPERTIES LABELS "unit;npu" TIMEOUT 300)
  endif()
endif()

# Optional: check src/rknn_abi.h against Rockchip's real header (not in this repository).
set(ORION_RKNN_API_HEADER "" CACHE FILEPATH "Path to Rockchip's rknn_api.h, to verify src/rknn_abi.h against it")
if(ORION_RKNN_API_HEADER)
  if(NOT EXISTS "${ORION_RKNN_API_HEADER}")
    message(FATAL_ERROR "ORION_RKNN_API_HEADER=${ORION_RKNN_API_HEADER} does not exist")
  endif()
  # Compile-only (an object library): the checks are static assertions.
  add_library(rknn_abi_check OBJECT tests/abi_check.c)
  target_include_directories(rknn_abi_check PRIVATE src)
  target_compile_definitions(rknn_abi_check PRIVATE "ORION_RKNN_API_HEADER_QUOTED=\"${ORION_RKNN_API_HEADER}\"")
  target_compile_options(rknn_abi_check PRIVATE -Wall -Wextra -Werror -Wno-unused-function)
  set_target_properties(rknn_abi_check PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED ON)
  message(STATUS "orion-npu: checking rknn_abi.h against ${ORION_RKNN_API_HEADER}")
endif()
