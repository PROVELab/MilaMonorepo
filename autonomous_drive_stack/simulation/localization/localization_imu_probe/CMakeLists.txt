cmake_minimum_required(VERSION 3.21)
project(localization_imu_probe LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros2_sensor_interface REQUIRED)
find_package(sensor_msgs REQUIRED)

# Build the filter from the localization directory in this worktree.
add_subdirectory(
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../localization"
  "${CMAKE_CURRENT_BINARY_DIR}/localization-core"
)

add_executable(imu_probe src/imu_probe.cpp)
target_compile_features(imu_probe PRIVATE cxx_std_23)

target_link_libraries(imu_probe loc_f64)

ament_target_dependencies(imu_probe
  rclcpp
  ros2_sensor_interface
  sensor_msgs
)

add_executable(synthetic_gps_probe src/synthetic_gps_probe.cpp)
target_compile_features(synthetic_gps_probe PRIVATE cxx_std_23)

target_link_libraries(synthetic_gps_probe loc_f64)

ament_target_dependencies(synthetic_gps_probe
  rclcpp
  ros2_sensor_interface
  sensor_msgs
)

install(
  TARGETS imu_probe synthetic_gps_probe
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
