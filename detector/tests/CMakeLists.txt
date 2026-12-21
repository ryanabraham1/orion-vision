function(hd_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE orion::detect orion_synth)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../src)
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "unit" TIMEOUT 600)
endfunction()

hd_test(test_tag_family)
hd_test(test_convention)
hd_test(test_api)
hd_test(test_kernels)
hd_test(test_determinism)
hd_test(test_alloc)
hd_test(test_detmath)
hd_test(test_xarch_consistency)
hd_test(test_smeared)
hd_test(test_steep)
hd_test(test_tracking)
add_test(NAME test_tracking_pattern_fit COMMAND test_tracking --pattern-fit)

# Robustness suite: ctest -L robustness. ORION_DETECTOR_ROBUST_SCALE scales iteration counts
# (sanitizer builds: e.g. 0.1). Failing frames are dumped to the build's robust_dumps directory.
set(_hd_dump "${CMAKE_CURRENT_BINARY_DIR}/robust_dumps")
file(MAKE_DIRECTORY ${_hd_dump})
set(_hd_tf 1)
if(ORION_DETECTOR_SANITIZE OR ORION_DETECTOR_TSAN OR CMAKE_CROSSCOMPILING)
  set(_hd_tf 40)
endif()
function(hd_robust_props name)
  set_tests_properties(${name} PROPERTIES LABELS "robustness" TIMEOUT 3600
    ENVIRONMENT "ORION_ROBUST_SCALE=${ORION_DETECTOR_ROBUST_SCALE};ORION_ROBUST_TIME_FACTOR=${_hd_tf};ORION_ROBUST_DUMP=${_hd_dump}")
endfunction()
function(hd_robust_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE orion::detect orion_synth)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/../src)
  target_compile_options(${name} PRIVATE -Wall -Wextra)
  add_test(NAME ${name} COMMAND ${name})
  hd_robust_props(${name})
endfunction()

hd_robust_test(test_robust_differential)
hd_robust_test(test_robust_damaged)
hd_robust_test(test_robust_adversarial)
hd_robust_test(test_robust_api)
hd_robust_test(test_robust_determinism)
hd_robust_test(test_robust_soak)
# The same with DetectorConfig::pattern_fit (adversarial, api and determinism cover it themselves;
# differential compares with upstream, which this path does not mirror).
foreach(t damaged soak)
  add_test(NAME test_robust_${t}_pattern_fit COMMAND test_robust_${t} --pattern-fit)
  hd_robust_props(test_robust_${t}_pattern_fit)
endforeach()

# Renders 22 full-size frames and runs the reference backend: slow under qemu.
set_tests_properties(test_xarch_consistency PROPERTIES TIMEOUT 3600)
# Tracking: identity, never-lose sequences, triggers, determinism, zero allocation. Sequence
# counts scale with ORION_DETECTOR_ROBUST_SCALE (sanitizer builds).
set_tests_properties(test_tracking test_tracking_pattern_fit PROPERTIES LABELS "unit" TIMEOUT 3600
  ENVIRONMENT "ORION_ROBUST_SCALE=${ORION_DETECTOR_ROBUST_SCALE}")
