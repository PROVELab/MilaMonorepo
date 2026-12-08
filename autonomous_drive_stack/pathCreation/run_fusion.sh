#!/bin/bash
# Real perception for Map_manual: Isaac cameras -> YOLO cone detector ->
# camera-lidar fusion -> /fusion/detections (what the object grid reads).
# Replaces cone_truth_detections.py: do NOT run both.
# Isaac must be started with run_purepursuit.py --flip-lidar.
cd /MilaMonorepo
ADS=autonomous_drive_stack
export PYTHONPATH=/MilaMonorepo/build/pydeps:$PYTHONPATH
trap 'kill 0' EXIT
( cd $ADS/perception && python3 detector_node.py --ros-args -p weights:=cone_v11m.pt -p frame_skip:=2 ) &
# Map_manual names the right camera "Right"; fusion's default is Prove_sim's "sim_camera".
./build/fusion/mila_ros --ros-args -p right.detection_frame:=Right &
wait
