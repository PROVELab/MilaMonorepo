# Standalone build of the localization_and_fusion route nodes (object grid,
# waypoint goal manager, map-goal-to-Ouster, live planner). Needs only ROS 2
# (Humble or Jazzy) and the planner library; no Ouster SDK or vcpkg.
#
#   source /opt/ros/$ROS_DISTRO/setup.bash
#   cmake -S autonomous_drive_stack/pathCreation/route_nodes -B build/route_nodes -DCMAKE_BUILD_TYPE=Release
#   cmake --build build/route_nodes -j
cmake_minimum_required(VERSION 3.19)
project(mila_route_nodes LANGUAGES CXX)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
get_filename_component(ADS ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
add_subdirectory(${ADS}/pathCreation prove_planner EXCLUDE_FROM_ALL)
set(MSGS rclcpp::rclcpp ${std_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS}
         ${nav_msgs_TARGETS} ${vision_msgs_TARGETS})
add_executable(mila_object_grid ${ADS}/sensorFusion/src/ObjectGridNode.cpp)
add_executable(mila_waypoint_goal_manager ${ADS}/pathCreation/src/WaypointGoalManager.cpp)
add_executable(mila_map_goal_to_ouster ${ADS}/pathCreation/src/MapGoalToOusterNode.cpp)
add_executable(mila_path_creation_live_planner ${ADS}/pathCreation/src/LivePlannerNode.cpp)
foreach(t mila_object_grid mila_waypoint_goal_manager mila_map_goal_to_ouster mila_path_creation_live_planner)
  target_compile_features(${t} PRIVATE cxx_std_17)
  target_link_libraries(${t} PRIVATE prove_planner ${MSGS})
endforeach()
