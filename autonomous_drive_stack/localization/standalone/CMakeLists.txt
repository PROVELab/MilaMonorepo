# Standalone build of mila_localization_ros for a plain ROS 2 install (Humble or
# Jazzy), without the stack's vcpkg setup. Same sources and same compile flags
# as ../CMakeLists.txt's ROS target (loc_all: magnetometer + expected accel).
#
# Needs: Eigen3, GeographicLib (Ubuntu 22.04: libgeographic-dev; 24.04:
# libgeographiclib-dev) and the header-only manif library (git clone).
#
#   cmake -S autonomous_drive_stack/localization/standalone \
#         -B build/localization -DMANIF_DIR=/path/to/manif
#   cmake --build build/localization -j4
#   ./build/localization/mila_localization_ros
cmake_minimum_required(VERSION 3.16)
project(mila_localization_standalone LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(LOC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(MANIF_DIR "" CACHE PATH "manif checkout (the folder holding include/ and external/)")
if(NOT EXISTS "${MANIF_DIR}/include/manif/SO3.h")
  message(FATAL_ERROR "Set -DMANIF_DIR to a manif checkout: git clone --depth 1 https://github.com/artivis/manif.git")
endif()

find_package(Eigen3 REQUIRED)
find_path(GEOGRAPHICLIB_INCLUDE_DIR GeographicLib/LocalCartesian.hpp REQUIRED)
find_library(GEOGRAPHICLIB_LIBRARY NAMES GeographicLib Geographic REQUIRED)

find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(mila_localization_ros
  ${LOC_DIR}/src/eskf.cpp
  ${LOC_DIR}/src/localizer.cpp
  ${LOC_DIR}/src/live_localizer.cpp
  ${LOC_DIR}/src/RosLocalizationNode.cpp)
# The code only uses C++20 (std::span, std::optional), so GCC 11 builds it.
target_compile_features(mila_localization_ros PRIVATE cxx_std_20)
target_compile_definitions(mila_localization_ros PRIVATE
  LOC_SCALAR=double LOC_USE_MAG=1 LOC_USE_EXPECTED_ACCEL=1)
target_include_directories(mila_localization_ros PRIVATE
  ${LOC_DIR}/include
  ${GEOGRAPHICLIB_INCLUDE_DIR}
  ${MANIF_DIR}/include
  ${MANIF_DIR}/external/tl)
target_link_libraries(mila_localization_ros PRIVATE
  Eigen3::Eigen
  ${GEOGRAPHICLIB_LIBRARY})
# ament_target_dependencies works on both Humble and Jazzy.
find_package(ament_cmake REQUIRED)
ament_target_dependencies(mila_localization_ros rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs)
