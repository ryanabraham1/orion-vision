# hyperion_calib — camera calibration (ChArUco / chessboard detection, session logic, solver).
cmake_minimum_required(VERSION 3.22)

find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d objdetect)

add_library(hyperion_calib STATIC src/calib.cpp)
target_include_directories(hyperion_calib PUBLIC include)
target_compile_features(hyperion_calib PUBLIC cxx_std_20)
target_compile_options(hyperion_calib PRIVATE -Wall -Wextra)
target_link_libraries(hyperion_calib PUBLIC opencv_core opencv_imgproc opencv_calib3d opencv_objdetect)
add_library(hyperion::calib ALIAS hyperion_calib)

if(HYPERION_BUILD_TESTS)
  add_executable(test_calib tests/test_calib.cpp)
  target_include_directories(test_calib PRIVATE ${CMAKE_SOURCE_DIR}/daemon/third_party/doctest)
  target_link_libraries(test_calib PRIVATE hyperion_calib)
  add_test(NAME calib.unit COMMAND test_calib)
  set_tests_properties(calib.unit PROPERTIES LABELS "unit")
endif()
