# PROVE Autonomous Drive Stack

## Run the full Map.usda demo

Use the lab's existing Isaac Sim installation, ROS 2 Jazzy Pixi workspace, and cone model. The [ROS integration README](simulation/ros_integration/README.md) describes the dependencies and the source of the model. This procedure runs the stock Map spawn with reliable point-cloud QoS, a 5 m centered goal, and a target of 0.50 m/s. Keep the controller disarmed until the checks below pass.

## Component guides

| Guide | Standalone check |
| --- | --- |
| [Perception](perception/README.md) | Camera images to 2D cone detections |
| [Camera–LiDAR fusion](sensorFusion/README.md) | Association tests or recorded ROS inputs to 3D cone observations |
| [Localization](localization/README.md) | Estimator tests and sensor-data replay |
| [Path creation](pathCreation/README.md) | Synthetic occupancy grids and planner diagnostics |
| [Pure pursuit](simulation/ros_integration/pursuit_branch/README.md) | Steering geometry and short-path braking |
| [Simulation sensor interfaces](simulation/localization/README.md) | Simulated IMU, magnetometer and other sensor inputs |

### Choose the stage

Open [Map.usda](simulation/isaac_stage/Map.usda) for the autonomous demo. The
pursuit bridge disables the stage's stock drive graph for the session.
[Map_manual.usda](simulation/isaac_stage/Map_manual.usda) is the manual-drive
stage. [start_full_demo.sh](start_full_demo.sh) is the earlier
localization and camera launcher. Use the procedure below to run the
camera–LiDAR fusion, planner, and pure pursuit together.

## Build and prepare the viewer

Run these commands on the lab machine. They use the checkout and Pixi workspace
paths expected by the Script Editor setup and map exporter.

```bash
export REPO="$HOME/MilaLocalizationIntegration"
export ROS_WS="$HOME/mila-ros-integration"
export SIM_ROS="$REPO/autonomous_drive_stack/simulation/ros_integration"
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd "$ROS_WS"

pixi run cmake -S "$REPO/autonomous_drive_stack/sensorFusion" \
  -B fusion-build-sparse-test -G Ninja -DCMAKE_BUILD_TYPE=Release -DMILA_BUILD_TESTS=ON &&
pixi run cmake --build fusion-build-sparse-test --parallel 2 &&
pixi run ctest --test-dir fusion-build-sparse-test --output-on-failure &&
pixi run cmake -S "$SIM_ROS" -B build-sim-ros -G Ninja -DCMAKE_BUILD_TYPE=Release &&
pixi run cmake --build build-sim-ros --parallel 2

install -m 644 "$SIM_ROS/mila_path_viewer.py" "$ROS_WS/mila_path_viewer.py"
test -s "$HOME/mila-weights/cone_v11m.pt"
```

## Start Isaac at the stock spawn

With the lab's Tailscale access, connect the Isaac client to the lab's configured stream and use 1280×720. For a fresh headless session, use the lab's native Isaac launcher.

```bash
cd /opt/isaacsim
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
./isaac-sim.streaming.sh \
  --/app/window/width=1280 --/app/window/height=720 \
  --/exts/omni.kit.livestream.app/primaryStream/allowDynamicResize=false \
  --/exts/omni.kit.livestream.app/primaryStream/publicIp="$(tailscale ip -4)" \
  --/exts/omni.kit.livestream.app/primaryStream/signalPort=49120 \
  --/exts/omni.kit.livestream.app/primaryStream/streamPort=47920
```

Open `autonomous_drive_stack/simulation/isaac_stage/Map.usda` from this checkout. Use Camera Light for the camera view. Paste the following into the Isaac Script Editor with the timeline stopped. The settings are applied to the session layer.

```python
import json
from pathlib import Path
import omni.timeline
import omni.usd
from pxr import Usd

assert omni.timeline.get_timeline_interface().is_stopped()
stage = omni.usd.get_context().get_stage()
assert stage.GetRootLayer().GetDisplayName() == "Map.usda"

with Usd.EditContext(stage, Usd.EditTarget(stage.GetSessionLayer())):
    for camera in ("Front_Camera", "Left_Camera", "Right_Camera"):
        for node in ("RenderProduct", "CameraInfoPublish", "RGBPublish"):
            prim = stage.GetPrimAtPath(f"/Graph/cameras/{camera}/{node}")
            assert prim.GetAttribute("inputs:enabled").Set(True)
    cloud = stage.GetPrimAtPath("/Graph/Ouster/PointCloudPublish")
    assert cloud.GetAttribute("inputs:qosProfile").Set(json.dumps({
        "history": "keepLast", "depth": 10, "reliability": "reliable",
        "durability": "volatile", "deadline": 0.0, "lifespan": 0.0,
        "liveliness": "systemDefault", "leaseDuration": 0.0,
    }))

sim_ros = (Path.home() / "MilaLocalizationIntegration"
           / "autonomous_drive_stack/simulation/ros_integration")
for name in ("export_map_world.py", "isaac_pursuit_bridge.py"):
    script = sim_ros / name
    exec(compile(script.read_text(), str(script), "exec"), globals())
```

Wait for the bridge to report that it is holding the brake.

## Run the stock course

Repeat the environment exports from the build section in each ROS terminal. Start these three processes in separate terminals while Isaac is stopped.

```bash
pixi run python -u "$SIM_ROS/start_mila_sensors.py" \
  --repo "$REPO" --workspace "$ROS_WS" \
  --trial-fusion --cloud-qos reliable --map-unknown-footprints --viewer
```

```bash
pixi run ./build-sim-ros/moving_planner_probe --ros-args \
  -p "map_file:=$ROS_WS/map_world.txt" \
  -p goal_forward_m:=5.0 -p goal_left_m:=0.0 \
  -p uncertainty_footprints_topic:=/fusion/detections_footprint_test_footprints \
  -r /ground_truth/pose:=/localization/pose \
  -r /fusion/detections:=/fusion/detections_footprint_test
```

```bash
pixi run python -u "$SIM_ROS/isaac_pure_pursuit.py" --ros-args \
  -p "map_file:=$ROS_WS/map_world.txt" -p target_speed_mps:=0.50 -p armed:=false \
  -r /ground_truth/pose:=/localization/pose
```

Forward port **8766** from the lab with VS Code Remote SSH and open `http://127.0.0.1:8766` locally. **Show full map** keeps the map scale and position fixed during the drive.

Press **Play**. Wait for localization `publish=yes` and several multi-pose paths. Confirm both endpoints on `/point_cloud` are reliable with `pixi run ros2 topic info /point_cloud --verbose`. Copy the planner's fixed world goal for this run.

The planner and controller should both subscribe to `/localization/pose`. The
path check below should return several poses before you arm.

```bash
pixi run ros2 topic info /localization/pose --verbose
timeout --kill-after=2s 20s pixi run ros2 topic echo /planner/moving_path \
  --once --filter 'm.header.frame_id == "world" and len(m.poses) > 1' |
  sed -n '1,14p'
```

Start recording in a fourth terminal if collecting acceptance evidence.

```bash
mkdir -p "$HOME/mila-recordings"
BAG="$HOME/mila-recordings/mila_demo_$(date +%Y%m%d_%H%M%S)"
pixi run ros2 bag record -s mcap -o "$BAG" --topics \
  /clock /rosout /ground_truth/pose /localization/pose \
  /planner/moving_path /planner/world_occupancy \
  /fusion/detections_footprint_test /fusion/detections_footprint_test_footprints
```

After the recorder subscribes, use a check terminal to arm and watch for arrival.

```bash
read -r -p "Fixed world goal X Y: " GX GY
pixi run ros2 param set /isaac_pure_pursuit armed true
timeout --kill-after=2s 120s pixi run ros2 topic echo /planner/moving_path \
  --once --filter "m.header.frame_id == 'world' and len(m.poses) == 1 and (m.poses[0].pose.position.x - ($GX))**2 + (m.poses[0].pose.position.y - ($GY))**2 <= 0.80**2"
```

Count a run when the car drives without an unexpected stop, publishes a one-pose path inside the goal tolerance, and stays still for at least three seconds while armed. Check `armed` before disarming. Stop the recorder with Ctrl+C.

```bash
pixi run ros2 param get /isaac_pure_pursuit armed
pixi run ros2 param set /isaac_pure_pursuit armed false
```

For another run, stop the recorder and ROS nodes with **Ctrl+C** and reopen
the stock stage. Discard any unsaved test edits, then repeat the Script Editor
setup and restart the planner and controller so the fixed goal is set from the
spawn again. If the bridge reports an occupied port, close the previous Isaac
session before installing it again.

### During a run

| Symptom | First check |
| --- | --- |
| No camera or LiDAR topics | Confirm Isaac is playing, the ROS bridge is enabled, and the simulator and nodes use the same domain and middleware. |
| Localization is still aligning | Keep the car stationary and wait for `publish=yes`. Inspect the IMU and magnetometer publishers if alignment stalls. |
| Empty path before arrival | Keep pursuit disarmed and inspect the planner warning. Use the fusion guide below to check the input for that timestamp. |
| Viewer seems stationary | Check that simulation time in the viewer advances. **Show full map** makes motion easier to judge against fixed map bounds. |

## Verified behavior and remaining checks

- One live stock-course rerun reached the goal with 102 multi-pose paths, 60 goal-hold paths, and zero empty paths. Speed dipped to about 0.21 m/s at a shorter approach path, then picked up without a near-stop.
- In the live blocked-course test, a cone placed 5.5 m ahead of the rear axle at spawn was measured by fusion, occupied its grid cell, and caused the planner to publish an empty path. Pursuit stayed disarmed during that check.
- Two more clean stock-course runs and a teammate startup from the committed checkout remain the handoff acceptance checks. Speed in wall time varies with Isaac's simulation rate.
