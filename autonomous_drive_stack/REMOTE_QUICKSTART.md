# Remote Isaac Sim: Pixi, lane detection, and cone detection

Run these commands on the remote Linux GPU machine over SSH. Tailscale
connects your laptop to that machine; WebRTC displays Isaac Sim. The Python
nodes and ROS run on the remote machine. This guide assumes the checkout is
`~/MilaMonorepo` and uses ROS 2 Jazzy.

## 1. Connect and install Pixi

From your laptop:

```bash
ssh YOUR_USER@TAILSCALE_IP
```

On the remote machine, install Pixi once if it is not already installed:

```bash
curl -fsSL https://pixi.sh/install.sh | bash
export PATH="$HOME/.pixi/bin:$PATH"
```

## 2. Install dependencies once

If `~/mila-ros-env/pixi.toml` already exists, reuse it and skip `pixi init`.
If imports and CUDA already work, keep the existing dependencies.

```bash
pixi init ~/mila-ros-env \
  -c https://prefix.dev/robostack-jazzy -c conda-forge
```

```bash
pixi add --manifest-path ~/mila-ros-env/pixi.toml \
  ros-jazzy-ros-base ros-jazzy-vision-msgs ros-jazzy-visualization-msgs \
  ros-jazzy-nav-msgs ros-jazzy-rmw-fastrtps-cpp numpy scipy

pixi add --manifest-path ~/mila-ros-env/pixi.toml --pypi \
  torch torchvision ultralytics opencv-python
```

Activate the environment and check dependencies:

```bash
pixi shell --manifest-path ~/mila-ros-env/pixi.toml
python -c "import rclpy, cv2, numpy, scipy, torch, ultralytics; print('Imports OK'); print('CUDA:', torch.cuda.is_available())"
```

CUDA should report `True` for GPU inference; otherwise check the NVIDIA driver
and PyTorch installation before proceeding. Preserve `pixi.toml` and
`pixi.lock` to reuse the resolved environment. Type `exit` to leave the shell.

Install Git LFS on the remote host if needed, then download the scene and cone
weight assets from the checked-out branch:

```bash
cd ~/MilaMonorepo
git lfs install --local
git lfs pull
```

For lane detection, clone the standalone model once (skip if already present)
and download its checkpoint:

```bash
git clone https://github.com/DRTS-Lab-Edge-AI-Optimization/CLRerNet-CULane-GPU-Profiling.git \
  "$HOME/clrernet_pt"

curl -fL --retry 3 \
  https://github.com/hirotomusiker/CLRerNet/releases/download/v0.1.0/clrernet_culane_dla34_ema.pth \
  -o "$HOME/clrernet_pt/clrernet_culane_dla34_ema.pth"
```

## 3. Prepare every ROS terminal

Use a separate SSH terminal for each long-running node. Activate Pixi once
per terminal, then set the same ROS domain as Isaac Sim (this example uses 0):

```bash
pixi shell --manifest-path ~/mila-ros-env/pixi.toml
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

Launch Isaac Sim separately in its own launch environment. Open the updated
`simulation/sim_assets/city_car_lane_test.usd` through WebRTC, resolve any
missing payloads, and press **Play**. Viewing the scene without playing it
does not publish camera frames.

```bash
ros2 topic list -t
ros2 topic hz /front/rgb
```

Press Ctrl+C after confirming a frame rate. These commands assume the scene
publishes `/{front,left,right}/rgb` and `/front/camera_info`. If topic names
differ, change the node parameters below to match.

## 4. Run the lane detector

The Python detector requires no CMake or colcon build.

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/lane_detection
python lane_clr_node_v5.py --ros-args \
  -r __ns:=/front \
  -p backend:=clrernet_pt \
  -p image_topic:=/front/rgb \
  -p info_topic:=/front/camera_info \
  -p model.src:="$HOME/clrernet_pt/src" \
  -p model.checkpoint:="$HOME/clrernet_pt/clrernet_culane_dla34_ema.pth" \
  -p model.conf:=0.15
```

The `0.15` threshold is a diagnostic setting used for this simulation and can
admit false positives. Magenta debug lines show raw detections. `model saw N`
counts raw lines; `kept N` counts lines surviving projection and geometric
filtering. Metric output still requires calibrated camera pose parameters;
the node defaults are placeholders. See [lane message details](lane_detection/LANE_LINES.md).

In another activated ROS terminal, inspect a complete message:

```bash
ros2 topic echo /front/lane_clr/lines --once --field data --full-length
```

## 5. Run the cone detector

In another activated ROS terminal:

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/perception
python detector_node.py --ros-args \
  -p weights:="$HOME/MilaMonorepo/autonomous_drive_stack/perception/cone_v11m.pt" \
  -p cameras.front.image_topic:=/front/rgb \
  -p cameras.left.image_topic:=/left/rgb \
  -p cameras.right.image_topic:=/right/rgb
```

This publishes `/detections/front`, `/detections/left`, and
`/detections/right`. The node selects CUDA automatically when available.
Use the cone weights explicitly: the default `yolov8n.pt` is a general object
model. Do not start `launch_perception.py` alongside this detector.

Check an output using best-effort QoS:

```bash
ros2 topic echo /detections/front --once --qos-reliability best_effort
```

## 6. Open the browser viewer

In another activated ROS terminal, choose one viewer mode. Both use port 8765;
stop the previous viewer with Ctrl+C before switching.

For lane overlays on the front camera and raw side cameras:

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/perception
python three_camera_viewer.py --ros-args \
  -p require_detections:=false \
  -r /camera/front/image_raw:=/front/lane_clr/debug \
  -r /camera/left/image_raw:=/left/rgb \
  -r /camera/right/image_raw:=/right/rgb
```

For cone bounding boxes on all three cameras (keep the cone detector running):

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/perception
python three_camera_viewer.py --ros-args \
  -r /camera/front/image_raw:=/front/rgb \
  -r /camera/left/image_raw:=/left/rgb \
  -r /camera/right/image_raw:=/right/rgb
```

Open `http://TAILSCALE_IP:8765` on your laptop. No graphical desktop or rqt is
needed. Black placeholder tiles mean no frames have been displayed; check
Play, topic names, ROS domain, and the node logs. Cone viewer mode waits for
timestamp-matched detection messages, including messages with empty detections.

## Optional: build the C++ fusion node

This build is not needed for the lane detector, cone detector, or viewer.
The current fusion targets require C++23. This does not build the separate
Path-Creation branch's C++17 planner or add a planner adapter.

```bash
pixi add --manifest-path ~/mila-ros-env/pixi.toml \
  cmake ninja cxx-compiler eigen

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  cmake -S ~/MilaMonorepo/autonomous_drive_stack \
  -B ~/mila-fusion-build -G Ninja \
  -DMILA_BUILD_OUSTER=OFF -DMILA_BUILD_TESTS=ON

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  cmake --build ~/mila-fusion-build -j4

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ctest --test-dir ~/mila-fusion-build --output-on-failure
```

Fusion also needs point clouds, camera calibration, and matching topic/frame
configuration. See the [fusion guide](sensorFusion/README.md) for its runtime
requirements. The optional build alone does not connect it to this scene.

References: [RoboStack setup](https://robostack.github.io/GettingStarted.html),
[Pixi PyTorch setup](https://pixi.prefix.dev/dev/python/pytorch/), and
[official CLRerNet weights](https://github.com/hirotomusiker/CLRerNet#model-preparation).
