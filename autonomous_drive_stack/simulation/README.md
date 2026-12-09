# Simulation

NVIDIA Isaac Sim setup for the PROVE autonomous EV.

For remote Linux access over Tailscale/WebRTC and a user-local Pixi ROS Jazzy
environment, see the [complete setup and fusion test guide](../sensorFusion/README.md).

## Main scene

**Open this file in Isaac Sim:** `isaac_sim/Prove_sim.usd`

This is the only scene you should use. All other `.usd` files in this directory are legacy and will be removed.

## Physics-vehicle variant (in progress)

`isaac_sim/Prove_sim_physics.usda` is a separate composition layer for testing
the real Mila PhysX Vehicle without modifying `Prove_sim.usd`. It references
`isaac_stage/mila_vehicle.usd` at `/Mila/Mila_Root`; that prim accepts
normalized PhysX `steer`, `accelerator`, and `brake0` commands.

The original `/Root/Car` remains temporarily as the established camera/LiDAR
sensor rig. After opening the physics stage, run this in Isaac's Script Editor:

```python
exec(compile(open(
    "/home/torrey/MilaMonorepo/autonomous_drive_stack/simulation/isaac_sim/"
    "setup_physics_vehicle.py"
).read(), "setup_physics_vehicle.py", "exec"))
```

The helper aligns the physical chassis to the existing car, turns off the
legacy car's rigid-body/collision physics, and makes the sensor rig follow the
chassis for the current Isaac session. It writes
`Prove_sim_physics_ready.usda`; re-run the helper after opening that saved file
because the per-frame follower is runtime-only. Then run
`setup_localization_publishers.py` as usual. It now prefers the physical
chassis for `/ground_truth/odom` and `/imu`.

Do not use `car_controls.py` with this variant: it moves `/Root/Car` by writing
transforms and is intentionally not a vehicle controller. The live
path-to-PhysX control bridge is the next integration step.

## Prerequisites

- NVIDIA Isaac Sim (the remote Linux smoke test used native 6.1.0-rc.26;
  the original scene workflow also used Windows)
- Git LFS installed before cloning this repo (the `.usd` files are LFS)

## Running

1. Open Isaac Sim
2. **File → Open** → `autonomous_drive_stack/simulation/isaac_sim/Prove_sim.usd`
3. Press **Play ▶** (triangle in the top toolbar)

Scene starts publishing these ROS2 topics automatically:

| Topic | Type | Notes |
|---|---|---|
| `/camera/front/image_raw` | sensor_msgs/Image | Frame `Front_camera` |
| `/camera/front/camera_info` | sensor_msgs/CameraInfo | Frame `Front_camera` |
| `/camera/left/image_raw` | sensor_msgs/Image | Frame `left_camera` |
| `/camera/left/camera_info` | sensor_msgs/CameraInfo | Frame `left_camera` |
| `/camera/right/image_raw` | sensor_msgs/Image | Frame `sim_camera` |
| `/camera/right/camera_info` | sensor_msgs/CameraInfo | Frame `Right` (differs from image label) |
| `/point_cloud` | sensor_msgs/PointCloud2 | Ouster OS1 LiDAR, frame `Ouster` |
| `/laser_scan` | sensor_msgs/LaserScan | 2D slice |

Sensor mounting transforms and coordinate conventions are documented in
[the fusion frame calibration](../sensorFusion/README.md#verified-isaac-sim-sensor-frames).
Camera field of view is derived from CameraInfo; fusion does not assume the
previously documented front/side HFOV values.

## Drive the car manually (optional)

1. **Window → Script Editor**
2. Open `isaac_sim/car_controls.py` in the Script Editor
3. Click **Run** (▶ in the script editor, NOT the main sim play)
4. Click once in the viewport to give it focus, then:
   - **I** = forward
   - **K** = backward
   - **J** = turn left
   - **L** = turn right

## Files in this directory

- `isaac_sim/Prove_sim.usd` — **the scene**
- `isaac_sim/Prove_sim_physics.usda` — separate stage that references the real PhysX vehicle
- `isaac_sim/setup_physics_vehicle.py` — aligns the vehicle and follows it with the legacy sensor rig
- `isaac_sim\Sensor_Placement_Model.usd"` — car CAD model (payload of Prove_sim)
- `isaac_sim/car_controls.py` — IJKL keyboard driving

## Legacy files to remove

- `FirstMilaStage_light.usda` — superseded by Prove_sim.usd
- `assets/buick/buick rivera-ANKA3DCITY_.usd` — old car model, unused

# Isaac Sim localization publishers

`isaac_sim/setup_localization_publishers.py` automates the one-time Isaac-side
part of the PR 38 sensor pipeline for `isaac_sim/Prove_sim.usd`. Run it in
Isaac Sim's **Script Editor** after opening the stage. It finds the real
`/Mila/Mila_Root` vehicle when present (otherwise the legacy `/Root/Car`),
attaches an IMU, publishes `/imu`, and publishes the selected physics body's
odometry as `/ground_truth/odom`.

On the 5070, paste this into the Script Editor:

```python
exec(compile(open(
    "/home/torrey/MilaMonorepo/autonomous_drive_stack/simulation/isaac_sim/"
    "setup_localization_publishers.py"
).read(), "setup_localization_publishers.py", "exec"))
```

It does not overwrite the working stage: it writes a sibling
`Prove_sim_localization.usda` file. Open that file for future localization
runs, start the normal fusion launcher, press **Play**, and use its
**Simulated localization** terminal. That terminal runs:

```text
/imu -> /imu_noisy and /mag -> mila_localization_ros
/ground_truth/odom -> simulated GPS -> mila_localization_ros
```

If the Script Editor reports that an IMU graph node type is unavailable, enable
Isaac Sim's ROS 2 Bridge and Physics Sensor Graph Nodes extensions, restart
Isaac Sim, and run the script again.
