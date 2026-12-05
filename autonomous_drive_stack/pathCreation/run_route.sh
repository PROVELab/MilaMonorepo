#!/bin/bash
cd /MilaMonorepo
B=./build/route_nodes
trap 'kill 0' EXIT
$B/mila_object_grid --ros-args -p minimum_object_dimension:=0.6 &
$B/mila_waypoint_goal_manager --ros-args \
  --params-file autonomous_drive_stack/pathCreation/config/waypoints_map_manual.yaml &
$B/mila_map_goal_to_ouster --ros-args -p lidar_x_body_m:=0.024 &
$B/mila_path_creation_live_planner --ros-args -p rear_axle_x_ouster_m:=1.414 &
wait
