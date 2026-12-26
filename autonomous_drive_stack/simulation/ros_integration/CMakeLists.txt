cmake_minimum_required(VERSION 3.21)
project(mila_sim_ros_integration LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

set(STACK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_subdirectory("${STACK_DIR}/pathCreation" planner EXCLUDE_FROM_ALL)
add_subdirectory("${STACK_DIR}/localization" localization EXCLUDE_FROM_ALL)

add_executable(moving_planner_probe moving_planner_probe.cpp)
target_compile_features(moving_planner_probe PRIVATE cxx_std_17)
ament_target_dependencies(moving_planner_probe
  builtin_interfaces geometry_msgs nav_msgs rclcpp vision_msgs visualization_msgs)
target_link_libraries(moving_planner_probe prove_planner Eigen3::Eigen)

add_executable(sim_localization_pose sim_localization_pose.cpp)
ament_target_dependencies(sim_localization_pose
  builtin_interfaces geometry_msgs rclcpp sensor_msgs)
target_link_libraries(sim_localization_pose loc_all)
