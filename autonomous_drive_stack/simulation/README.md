# Simulation

NVIDIA Isaac Sim setup for the PROVE autonomous EV.

For remote Linux access over Tailscale/WebRTC and a user-local Pixi ROS Jazzy
environment, see the [complete setup and fusion test guide](../sensorFusion/README.md).

## Main scene

**Open this file in Isaac Sim:** `isaac_sim/Prove_sim.usd`

This is the only scene you should use. All other `.usd` files in this directory are legacy and will be removed.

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
- `isaac_sim\Sensor_Placement_Model.usd"` — car CAD model (payload of Prove_sim)
- `isaac_sim/car_controls.py` — IJKL keyboard driving

## Legacy files to remove

- `FirstMilaStage_light.usda` — superseded by Prove_sim.usd
- `assets/buick/buick rivera-ANKA3DCITY_.usd` — old car model, unused
