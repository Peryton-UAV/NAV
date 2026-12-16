# Standalone tests for the GCS SLAM link (no QGC needed). Qt 6.4+.
cmake_minimum_required(VERSION 3.16)
project(peryton_gcs_tests LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_AUTOMOC ON)
find_package(Qt6 REQUIRED COMPONENTS Core Gui Network Quick Test)
add_executable(test_slamlink test_slamlink.cc ../custom/src/Slam/SlamLink.cc ../custom/src/Slam/SlamLink.h)
target_include_directories(test_slamlink PRIVATE ../custom/src/Slam)
target_link_libraries(test_slamlink PRIVATE Qt6::Core Qt6::Gui Qt6::Network Qt6::Quick Qt6::Test)
