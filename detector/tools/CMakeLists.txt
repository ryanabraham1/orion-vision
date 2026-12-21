# Synthetic renderer (shared by tests, dataset generator, evaluator and benchmark).
add_library(orion_synth STATIC synth/synth.cpp)
target_include_directories(orion_synth PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/synth
                           ${CMAKE_CURRENT_SOURCE_DIR}/../src)  # detmath.h (portable libm)
target_link_libraries(orion_synth PUBLIC orion::detect)
target_compile_options(orion_synth PRIVATE -Wall -Wextra)
find_package(libjpeg-turbo QUIET CONFIG)
if(TARGET libjpeg-turbo::turbojpeg-static)
  target_link_libraries(orion_synth PRIVATE libjpeg-turbo::turbojpeg-static)
  target_compile_definitions(orion_synth PUBLIC ORION_SYNTH_HAVE_JPEG=1)
  message(STATUS "orion_synth: JPEG support via libjpeg-turbo")
else()
  message(STATUS "orion_synth: no libjpeg-turbo, JPEG degradation disabled")
endif()
target_sources(orion_synth PRIVATE synth/dataset.cpp synth/eval.cpp synth/sequence.cpp synth/seq_eval.cpp)

add_executable(orion-dataset eval/dataset_main.cpp)
target_link_libraries(orion-dataset PRIVATE orion_synth)
add_executable(orion-eval eval/eval_main.cpp)
target_link_libraries(orion-eval PRIVATE orion_synth)
target_include_directories(orion-eval PRIVATE eval)

# Accuracy gate: generate the dataset once into the build tree, then compare fast vs reference.
set(ORION_DATASET_DIR "${CMAKE_BINARY_DIR}/dataset" CACHE PATH "Synthetic accuracy dataset location")
set(ORION_DATASET_FRAMES 2000 CACHE STRING "Frames in the accuracy dataset")
if(NOT CMAKE_CROSSCOMPILING)
  add_test(NAME accuracy_dataset COMMAND orion-dataset --out ${ORION_DATASET_DIR} --frames ${ORION_DATASET_FRAMES} --seed 1)
  set_tests_properties(accuracy_dataset PROPERTIES LABELS "accuracy" FIXTURES_SETUP dataset TIMEOUT 3600)
  add_test(NAME accuracy_gate COMMAND orion-eval --dataset ${ORION_DATASET_DIR} --gate --cov-check 1.2,3.5
           --json ${CMAKE_BINARY_DIR}/accuracy.json)
  set_tests_properties(accuracy_gate PROPERTIES LABELS "accuracy" FIXTURES_REQUIRED dataset TIMEOUT 3600)
  add_test(NAME accuracy_gate_pattern_fit COMMAND orion-eval --dataset ${ORION_DATASET_DIR} --gate --cov-check 1.2,3.5
           --a pattern_fit=1 --json ${CMAKE_BINARY_DIR}/accuracy_pattern_fit.json)
  set_tests_properties(accuracy_gate_pattern_fit PROPERTIES LABELS "accuracy" FIXTURES_REQUIRED dataset TIMEOUT 3600)
  # Corner-covariance calibration must not rot: mean squared Mahalanobis corner error of the fast
  # backend vs ground truth must stay in [1.2, 3.5] (ideal 2) overall AND in every GT-size bucket x
  # fitted / fallback cell with >= 150 corners, at the gate resolution (first 300 dataset frames,
  # generated in memory) and at 800x600 / 640x480 (same recipe, --gen-size). Calibrated values on
  # 2000 frames: overall 1.91 / 2.12 / 2.15, cells 1.40 .. 3.10 (DESIGN.md 4.1).
  add_test(NAME corner_cov_consistency COMMAND orion-eval --generate 300 --seed 1 --jobs 2 --no-b
           --cov-check 1.2,3.5 --cov-min-n 150 --misses 0)
  add_test(NAME corner_cov_consistency_800 COMMAND orion-eval --generate 400 --seed 1 --gen-size 800x600 --jobs 2
           --no-b --cov-check 1.2,3.5 --cov-min-n 150 --misses 0)
  add_test(NAME corner_cov_consistency_640 COMMAND orion-eval --generate 400 --seed 1 --gen-size 640x480 --jobs 2
           --no-b --cov-check 1.2,3.5 --cov-min-n 150 --misses 0)
  # The same for DetectorConfig::pattern_fit. On these 300 frames the 40-250 px cells read 1.06 / 1.11
  # (claimed errors slightly larger than the true ones, the safe side); on the 2000-frame dataset every
  # cell is above 1.2 and accuracy_gate_pattern_fit checks that. The upper bound is the same.
  add_test(NAME corner_cov_consistency_pattern_fit COMMAND orion-eval --generate 300 --seed 1 --jobs 2 --no-b
           --a pattern_fit=1 --cov-check 1.0,3.5 --cov-min-n 150 --misses 0)
  set_tests_properties(corner_cov_consistency corner_cov_consistency_800 corner_cov_consistency_640
                       corner_cov_consistency_pattern_fit
                       PROPERTIES LABELS "unit" TIMEOUT 1200)
  # The opt-in fast_quads path must keep the default path's recall and corner error in every bucket
  # (tilt, size, occlusion, ...).
  add_test(NAME fast_quads_accuracy COMMAND orion-eval --generate 200 --seed 31337 --jobs 2 --gate
           --a backend=fast --a fast_quads=1 --b backend=fast --b fast_quads=0)
  set_tests_properties(fast_quads_accuracy PROPERTIES LABELS "unit" TIMEOUT 1200)
endif()

add_executable(orion-bench bench/bench_main.cpp)
target_link_libraries(orion-bench PRIVATE orion_synth)
install(TARGETS orion-bench RUNTIME DESTINATION bin)

# Head-to-head runner (napa_compare/README.md). This target is Orion only; the NAPA variant of the same
# source is built by napa_compare/fetch_napa.sh against a locally fetched NAPA and is never installed.
add_executable(orion-pgm-runner napa_compare/runner.cpp)
target_link_libraries(orion-pgm-runner PRIVATE orion::detect)
target_compile_options(orion-pgm-runner PRIVATE -Wall -Wextra)
