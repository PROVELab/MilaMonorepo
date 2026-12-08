# Standalone build of the camera-lidar fusion node (mila_ros) for a plain ROS 2
# install (Humble or Jazzy), without the stack's Pixi/vcpkg setup. Same
# sources as ../../CMakeLists.txt's mila_projection + mila_ros targets.
#
# Needs: Eigen3, rclcpp, sensor_msgs, vision_msgs.
#
#   cmake -S autonomous_drive_stack/sensorFusion/standalone -B build/fusion
#   cmake --build build/fusion -j4
#   ./build/fusion/mila_ros
cmake_minimum_required(VERSION 3.20)
project(mila_fusion_standalone LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(FUSION_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Eigen3 REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

add_executable(mila_ros
  ${FUSION_DIR}/src/Projection.cpp
  ${FUSION_DIR}/src/Association.cpp
  ${FUSION_DIR}/src/RosFusionNode.cpp
  ${FUSION_DIR}/src/main.cpp)
# GCC 11 (Humble) maps this to -std=c++2b, which covers what fusion uses.
target_compile_features(mila_ros PRIVATE cxx_std_23)
set_target_properties(mila_ros PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(mila_ros PRIVATE ${FUSION_DIR}/include)
# Plain signature (no PRIVATE): Humble's ament_target_dependencies uses the
# plain form, and CMake refuses to mix the two on one target.
target_link_libraries(mila_ros Eigen3::Eigen)
ament_target_dependencies(mila_ros rclcpp sensor_msgs vision_msgs)
