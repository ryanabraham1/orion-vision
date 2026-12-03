# Cross-compile for the Orange Pi 5 (RK3588, Cortex-A76/A55) using zig as the C/C++ compiler.
#   . scripts/env.sh
#   cmake -S . -B build/arm64 -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-zig.cmake
# HYPERION_ZIG_TARGET env: aarch64-linux-musl (default, static, runs under qemu-aarch64 with no sysroot)
#                          aarch64-linux-gnu.2.31 (dynamic glibc, for release builds that dlopen vendor libs)
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
get_filename_component(_tc "${CMAKE_CURRENT_LIST_DIR}/../scripts/toolchain" ABSOLUTE)
set(CMAKE_C_COMPILER   "${_tc}/zig-cc")
set(CMAKE_CXX_COMPILER "${_tc}/zig-c++")
set(CMAKE_AR           "${_tc}/zig-ar" CACHE FILEPATH "")
set(CMAKE_RANLIB       "${_tc}/zig-ranlib" CACHE FILEPATH "")
set(CMAKE_CROSSCOMPILING_EMULATOR qemu-aarch64)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
# zig's linker driver rejects --dependency-file (emitted by CMake >= 3.27 for link depfiles).
set(CMAKE_LINK_DEPENDS_USE_LINKER OFF CACHE BOOL "" FORCE)
