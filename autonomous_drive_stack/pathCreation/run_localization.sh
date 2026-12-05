#!/bin/bash
# Real localization for Map_manual: Isaac /imu -> noise + magnetometer adapters
# -> their ESKF (mila_localization_ros) -> /localization/pose + /localization/ready.
# Replaces ground_truth_localization_relay.py: do NOT run both.
# Isaac must be started with run_purepursuit.py --imu.
cd /MilaMonorepo
ADS=autonomous_drive_stack
trap 'kill 0' EXIT
python3 $ADS/pathCreation/route_nodes/ground_truth_odom_relay.py &
python3 $ADS/simulation/localization/imu_noise_injector.py &
python3 $ADS/simulation/localization/magnetometer_simulator.py &
./build/localization/mila_localization_ros &
wait
