cmake_minimum_required(VERSION 3.21)
project(mila_sensor_fusion LANGUAGES CXX)

find_package(Eigen3 CONFIG REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(mila_projection
  src/Projection.cpp
  src/Association.cpp
)

target_compile_features(mila_projection PUBLIC cxx_std_23)
set_target_properties(mila_projection PROPERTIES CXX_EXTENSIONS OFF)

target_include_directories(mila_projection PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(mila_projection PUBLIC Eigen3::Eigen)

add_executable(mila_ros
  src/main.cpp
  src/RosFusionNode.cpp
)

target_compile_features(mila_ros PRIVATE cxx_std_23)
set_target_properties(mila_ros PROPERTIES CXX_EXTENSIONS OFF)

target_link_libraries(mila_ros PRIVATE
  mila_projection
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
)

option(MILA_BUILD_TESTS "Build fusion tests" ON)

if(MILA_BUILD_TESTS)
  enable_testing()

  add_executable(mila_association_tests
    tests/AssociationTest.cpp
  )
  target_link_libraries(mila_association_tests PRIVATE mila_projection)
  add_test(NAME fusion.association COMMAND mila_association_tests)

  add_executable(mila_frame_tests
    tests/IsaacSimCalibrationTest.cpp
  )
  target_link_libraries(mila_frame_tests PRIVATE mila_projection)
  add_test(NAME fusion.isaac_frames COMMAND mila_frame_tests)
endif()