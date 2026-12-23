# Isaac Sim ROS integration

This demo plans and follows a path on the parking lot in `Map.usda` using camera and LiDAR fusion, the world-frame planner, the ESKF pose, and the pure-pursuit controller. The localization adapter derives synthetic GPS fixes from Isaac ground truth and uses the simulated noisy IMU and magnetometer. Both planning and steering consume the ESKF output. For this test, the magnetometer profile preserves white noise and omits hard-iron and soft-iron distortion.

## Setup

Use the Jazzy Pixi workspace from the Isaac integration. It needs the ROS message and build packages, NumPy and the perception dependencies, plus Eigen, GeographicLib C++, manif, and GoogleTest. Set the checkout and environment paths in each terminal used below.

```bash
STACK="$HOME/MilaLocalizationIntegration/autonomous_drive_stack"
SIM_ROS="$STACK/simulation/ros_integration"
PIXI_DIR="$HOME/mila-ros-integration"
cd "$PIXI_DIR"
```

Build the planner and localization executables.

```bash
pixi run cmake -S "$SIM_ROS" -B "$PIXI_DIR/build-sim-ros" -G Ninja   -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build "$PIXI_DIR/build-sim-ros" --parallel 2
```

Use the Map-compatible detector and build of `mila_ros`. The integration tested `cone_v11m.pt` from the fusion branch at `79ca924c`. To recover that copy when the branch is available, run these commands once.

```bash
mkdir -p "$HOME/mila-weights"
git -C "$STACK" fetch origin isaac-sim-fusion
(
  set -o noclobber
  git -C "$STACK" show 79ca924c:autonomous_drive_stack/perception/cone_v11m.pt \
    > "$HOME/mila-weights/cone_v11m.pt"
)
```

Build fusion with the Map calibration from the integration checkout.

```bash
pixi run cmake -S "$STACK/sensorFusion" -B "$PIXI_DIR/fusion-build" -G Ninja   -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
pixi run cmake --build "$PIXI_DIR/fusion-build" --parallel 2
```

The two files in `pursuit_branch/` are unchanged controller sources from `user/chris/pure-pursuit` at `432d4cf8be5be6da502872497b6ebbeff903afd3`.

## Run in Isaac Sim

Open `autonomous_drive_stack/simulation/isaac_stage/Map.usda`. While stopped, run `export_map_world.py` in Isaac's Script Editor. It writes `~/mila-ros-integration/map_world.txt` with the world floor polygon and vehicle mounts. Re-export after changing the floor or mounts.

While still stopped, run `isaac_pursuit_bridge.py` in the Script Editor. It holds the brake and disables the stock drive graph for this run. Clear the short test route before arming pursuit.

Start the detector and fusion in separate terminals. Check the front camera image and the detector output before arming. The live test used Camera Light for a visible cone image. Replace the weights path with your local copy.

```bash
pixi run python -u "$STACK/perception/detector_node.py" --ros-args   -p "weights:=$HOME/mila-weights/cone_v11m.pt"
```

```bash
pixi run "$PIXI_DIR/fusion-build/mila_ros" --ros-args -p calibration_scene:=Map
```

Run one IMU publisher and one magnetometer publisher in separate terminals.

```bash
pixi run python -u "$STACK/simulation/localization/imu_noise_injector.py"
```

```bash
pixi run python -u "$STACK/simulation/localization/magnetometer_simulator.py"   --ros-args -p "config_file:=$SIM_ROS/calibrated-mag.xml"
```

Start the localizer, then press Play and keep the car stationary through alignment.

```bash
pixi run "$PIXI_DIR/build-sim-ros/sim_localization_pose"
```

Wait for `status=2 faults=0x0` and `publish=yes`. Verify `/localization/pose` is in `world` and agrees with the parked vehicle position and heading.

Start the planner and pursuit in separate terminals.

```bash
pixi run "$PIXI_DIR/build-sim-ros/moving_planner_probe" --ros-args   -p "map_file:=$PIXI_DIR/map_world.txt"   -p goal_forward_m:=8.0 -p goal_left_m:=-2.5   -r /ground_truth/pose:=/localization/pose
```

```bash
pixi run python "$SIM_ROS/isaac_pure_pursuit.py" --ros-args   -p "map_file:=$PIXI_DIR/map_world.txt"   -p target_speed_mps:=0.50 -p armed:=false   -r /ground_truth/pose:=/localization/pose
```

Check that both consumers are subscribed to `/localization/pose`. Copy the new fixed world goal from the planner log. Start the following subscriber in one terminal and arm pursuit in another. Enter the printed X and Y as two numbers separated by a space.

```bash
pixi run ros2 topic info /localization/pose --verbose
read -r -p "Fixed world goal X Y: " GX GY
timeout --kill-after=2s 120s pixi run ros2 topic echo /planner/moving_path   --once --filter "len(m.poses) == 1 and (m.poses[0].pose.position.x - ($GX))**2 + (m.poses[0].pose.position.y - ($GY))**2 <= 0.80**2" |
  sed -n '1,21p'
```

```bash
pixi run ros2 param set /isaac_pure_pursuit armed true
```

A one-pose path within 0.80 m of the goal means the planner accepted the final position. Verify the vehicle stays stopped while pursuit remains armed, then disarm it.

```bash
pixi run ros2 param get /isaac_pure_pursuit armed
pixi run ros2 param set /isaac_pure_pursuit armed false
```

To restore the original drive graph, stop Isaac and run the bridge script with `ENABLE = False`.
