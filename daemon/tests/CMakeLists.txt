# oriond unit tests (doctest) + e2e / fault suites (Python, labelled so CI's `-LE "slow|e2e"` skips them).
add_executable(test_daemon
  main.cpp
  test_time_sync.cpp
  test_pose.cpp
  test_hints.cpp
  test_obs_packet.cpp
  test_config.cpp
  test_decode.cpp
  test_v4l2_logic.cpp
  test_record.cpp
  test_misc.cpp
  test_quirks.cpp
  test_reliability.cpp
  test_discovery.cpp
  test_governor.cpp
  test_objdet.cpp
)
target_include_directories(test_daemon PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/doctest)
target_link_libraries(test_daemon PRIVATE oriond_core libjpeg-turbo::turbojpeg-static)
target_compile_definitions(test_daemon PRIVATE ORION_TESTDATA_DIR="${CMAKE_SOURCE_DIR}/docs/testdata")
# The NPU worker and the object pipeline are tested against the mock runtime where it is built
# (host builds; the worker needs glibc, so not in the static cross build).
if(TARGET orion-npu AND TARGET mockrknnrt)
  target_compile_definitions(test_daemon PRIVATE
    ORION_TEST_NPU_WORKER="$<TARGET_FILE:orion-npu>"
    ORION_TEST_MOCK_RKNN="$<TARGET_FILE:mockrknnrt>")
  add_dependencies(test_daemon orion-npu mockrknnrt)
endif()
target_compile_options(test_daemon PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
if(CMAKE_CROSSCOMPILING)
  target_link_options(test_daemon PRIVATE -static)
endif()
add_test(NAME daemon.unit COMMAND test_daemon)
set_tests_properties(daemon.unit PROPERTIES LABELS "unit" TIMEOUT 600)
# The MP4 export test runs a real ffmpeg when one is found ($ORION_FFMPEG, PATH, or the
# imageio-ffmpeg binary in the repo's Python venv); without one it only checks the pure logic.
if(NOT CMAKE_CROSSCOMPILING)
  file(GLOB _orion_test_ffmpeg "${CMAKE_SOURCE_DIR}/.deps/py/venv/lib/python3*/site-packages/imageio_ffmpeg/binaries/ffmpeg-*")
  if(_orion_test_ffmpeg)
    list(GET _orion_test_ffmpeg 0 _orion_test_ffmpeg)
    set_tests_properties(daemon.unit PROPERTIES ENVIRONMENT "ORION_TEST_FFMPEG=${_orion_test_ffmpeg}")
  endif()
endif()

# Offline study of the weighted pose solve on the synthetic scene (prints tables; not a test).
add_executable(pose_study EXCLUDE_FROM_ALL pose_study.cpp)
target_link_libraries(pose_study PRIVATE oriond_core libjpeg-turbo::turbojpeg-static)
target_compile_options(pose_study PRIVATE -Wall -Wextra -Wno-missing-field-initializers)

# The parallel JPEG decoder against libjpeg-turbo on a directory of PGM frames: pixel identity,
# damaged streams, timing (docs/PARALLEL_JPEG.md; not a test).
add_executable(jpeg_bench EXCLUDE_FROM_ALL jpeg_bench.cpp)
target_link_libraries(jpeg_bench PRIVATE oriond_core libjpeg-turbo::jpeg-static)
target_compile_options(jpeg_bench PRIVATE -Wall -Wextra)
if(CMAKE_CROSSCOMPILING)
  target_link_options(jpeg_bench PRIVATE -static)
endif()

# End-to-end and fault-injection suites drive the real binary (host only; need the Python venv).
if(NOT CMAKE_CROSSCOMPILING)
  set(_py ${CMAKE_SOURCE_DIR}/.deps/py/venv/bin/python)
  if(EXISTS ${_py})
    add_test(NAME daemon.e2e COMMAND ${_py} ${CMAKE_CURRENT_SOURCE_DIR}/e2e.py --binary $<TARGET_FILE:oriond>)
    set_tests_properties(daemon.e2e PROPERTIES LABELS "e2e;slow" TIMEOUT 1200 RUN_SERIAL TRUE)
    # Two oriond on one "robot", robot code's limits, camera quirks, logs, update and address API.
    add_test(NAME daemon.reliability-e2e COMMAND ${_py} ${CMAKE_CURRENT_SOURCE_DIR}/reliability_e2e.py --binary $<TARGET_FILE:oriond>)
    set_tests_properties(daemon.reliability-e2e PROPERTIES LABELS "e2e;slow" TIMEOUT 300 RUN_SERIAL TRUE)
    add_test(NAME packaging COMMAND ${_py} ${CMAKE_SOURCE_DIR}/packaging/tests/test_packaging.py --binary $<TARGET_FILE:oriond>)
    set_tests_properties(packaging PROPERTIES LABELS "unit;tools" TIMEOUT 300)
    add_test(NAME tools.orion-sync COMMAND ${_py} ${CMAKE_SOURCE_DIR}/tools/tests/test_orion_sync.py)
    set_tests_properties(tools.orion-sync PROPERTIES LABELS "unit;tools" TIMEOUT 300)
    add_test(NAME daemon.faults COMMAND ${_py} ${CMAKE_CURRENT_SOURCE_DIR}/faults.py --binary $<TARGET_FILE:oriond>)
    set_tests_properties(daemon.faults PROPERTIES LABELS "faults;e2e;slow" TIMEOUT 3600 RUN_SERIAL TRUE)
    # Object detection against the mock NPU runtime (real oriond + real orion-npu worker).
    if(TARGET orion-npu AND TARGET mockrknnrt)
      add_test(NAME daemon.objdet-e2e COMMAND ${_py} ${CMAKE_CURRENT_SOURCE_DIR}/objdet_e2e.py --binary $<TARGET_FILE:oriond>
               --npu-worker $<TARGET_FILE:orion-npu> --mock-lib $<TARGET_FILE:mockrknnrt>)
      set_tests_properties(daemon.objdet-e2e PROPERTIES LABELS "e2e;slow;objdet" TIMEOUT 900 RUN_SERIAL TRUE)
    endif()
    # robotlib robot program (real WPILib 2026 + 2027 ntcore) <-> oriond; skipped (77) without WPILib
    add_test(NAME daemon.robot-e2e COMMAND ${_py} ${CMAKE_CURRENT_SOURCE_DIR}/robot_e2e/run.py --binary $<TARGET_FILE:oriond>)
    set_tests_properties(daemon.robot-e2e PROPERTIES LABELS "e2e;robot" TIMEOUT 900 RUN_SERIAL TRUE SKIP_RETURN_CODE 77)
  endif()
endif()
