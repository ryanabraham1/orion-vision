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
  # Corner-covariance calibration must not rot: mean squared Mahalanobis corner error of the fast
  # backend vs ground truth on the first 300 dataset frames (generated in memory) must stay in
  # [1.2, 3.5] (calibrated value 1.55; 1.47 on all 2000 frames; ideal 2).
  add_test(NAME corner_cov_consistency COMMAND orion-eval --generate 300 --seed 1 --jobs 2 --cov-check 1.2,3.5 --misses 0)
  set_tests_properties(corner_cov_consistency PROPERTIES LABELS "unit" TIMEOUT 1200)
endif()

add_executable(orion-bench bench/bench_main.cpp)
target_link_libraries(orion-bench PRIVATE orion_synth)
install(TARGETS orion-bench RUNTIME DESTINATION bin)
