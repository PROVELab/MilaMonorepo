cmake_minimum_required(VERSION 3.19)

project(MilaAutonomyStack
    VERSION 1.0.0
    LANGUAGES CXX
)

# Base C++ standard for dependencies (Ouster SDK requires C++17)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# auto detection by sdk

set(SENSOR_HOSTNAME "169.254.201.112")

include(CTest)
add_subdirectory(pathCreation)
# GPS/RTK + IMU error-state EKF localization.
add_subdirectory(localization)

# Suppress GCC 15/16's strict template body checking on spdlog
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION
   VERSION_GREATER_EQUAL 15)
    add_compile_options(-Wno-template-body)
endif()


# Simulation fusion does not need the physical Ouster driver.
option(MILA_BUILD_OUSTER "Build Ouster driver and sensor configuration executable" ON)
if(MILA_BUILD_OUSTER)
    add_subdirectory(thirdparty/ouster-sdk)
endif()
find_package(Eigen3 CONFIG REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

add_library(mila_projection
    sensorFusion/src/Projection.cpp
    sensorFusion/src/Association.cpp
)
target_compile_features(mila_projection PUBLIC cxx_std_23)
set_target_properties(mila_projection PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(mila_projection PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/sensorFusion/include)
target_link_libraries(mila_projection PUBLIC Eigen3::Eigen)

# Do not enable the Ouster SDK's separate BUILD_TESTING option.
option(MILA_BUILD_TESTS "Build Mila projection and association tests" OFF)

if(MILA_BUILD_TESTS)
    enable_testing()
    add_executable(mila_association_tests sensorFusion/tests/AssociationTest.cpp)
    target_link_libraries(mila_association_tests PRIVATE mila_projection)
    add_test(NAME fusion.association COMMAND mila_association_tests)
    add_executable(mila_frame_tests sensorFusion/tests/IsaacSimCalibrationTest.cpp)
    target_link_libraries(mila_frame_tests PRIVATE mila_projection)
    add_test(NAME fusion.isaac_frames COMMAND mila_frame_tests)
endif()

if(MILA_BUILD_OUSTER)
    find_package(visualization_msgs REQUIRED)
    # LiDAR reader / PointCloud2 conversion
    file(GLOB MILA_LIDAR_SOURCES CONFIGURE_DEPENDS
         ${CMAKE_CURRENT_SOURCE_DIR}/lidar/src/*.cpp)
    add_library(mila_lidar ${MILA_LIDAR_SOURCES})
    target_compile_features(mila_lidar PUBLIC cxx_std_23)
    set_target_properties(mila_lidar PROPERTIES CXX_EXTENSIONS OFF)
    target_include_directories(mila_lidar PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/lidar/include)
    target_link_libraries(mila_lidar PUBLIC
        ouster_client
        ouster_sensor
        ouster_sensor
        ouster_osf
        rclcpp::rclcpp
        ${sensor_msgs_TARGETS}
    )

    # Autonomy executable
    add_executable(main src/main.cpp)
    target_compile_definitions(main PRIVATE SENSOR_HOSTNAME="${SENSOR_HOSTNAME}")
    set_target_properties(main PROPERTIES CXX_STANDARD 23)

    target_include_directories(main PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    # https://docs.ouster.com/sdk-docs/cpp/api_cpp/namespace_ouster__sdk.html
    target_link_libraries(main PRIVATE
        mila_lidar
        ouster_client
        ouster_osf
        ouster_sensor
        ouster_pcap
        ouster_perception
        rclcpp::rclcpp
        ${sensor_msgs_TARGETS}
        ${visualization_msgs_TARGETS}
    )

endif()

add_executable(mila_ros
    sensorFusion/src/main.cpp
    sensorFusion/src/RosFusionNode.cpp
)
target_link_libraries(mila_ros PRIVATE
    mila_projection
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${vision_msgs_TARGETS}
)

# Live adapter for the first path-creation integration step. It deliberately
# publishes only an obstacle grid; path planning still needs lane boundaries,
# a vehicle pose, and a goal supplied by their respective systems.
add_executable(mila_object_grid
    sensorFusion/src/ObjectGridNode.cpp
)
target_compile_features(mila_object_grid PRIVATE cxx_std_23)
target_link_libraries(mila_object_grid PRIVATE
    prove_planner
    rclcpp::rclcpp
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${vision_msgs_TARGETS}
)

add_executable(mila_waypoint_goal_manager
    pathCreation/src/WaypointGoalManager.cpp
)
target_compile_features(mila_waypoint_goal_manager PRIVATE cxx_std_23)
target_link_libraries(mila_waypoint_goal_manager PRIVATE
    prove_planner
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${std_msgs_TARGETS}
)

add_executable(mila_map_goal_to_ouster
    pathCreation/src/MapGoalToOusterNode.cpp
)
target_compile_features(mila_map_goal_to_ouster PRIVATE cxx_std_23)
target_link_libraries(mila_map_goal_to_ouster PRIVATE
    prove_planner
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${std_msgs_TARGETS}
)

add_executable(mila_path_creation_live_planner
    pathCreation/src/LivePlannerNode.cpp
)
target_compile_features(mila_path_creation_live_planner PRIVATE cxx_std_23)
target_link_libraries(mila_path_creation_live_planner PRIVATE
    prove_planner
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${std_msgs_TARGETS}
)
