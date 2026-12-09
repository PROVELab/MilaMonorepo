# Isaac Sim camera–LiDAR fusion: remote setup and testing

This guide records the setup used to run the camera detector, browser viewer,
and basic C++ fusion node alongside a remotely accessed Isaac Sim instance.
The remote machine had no system ROS installation at `/opt/ros`, so we used
**ROS 2 Jazzy through Pixi/RoboStack in a user-local environment dedicated to
this project**. That environment lives at `~/mila-ros-env`, outside the Git
checkout; it does not require Docker or administrator access.

## What runs where

| Location | Runs |
| --- | --- |
| Local laptop | Tailscale, SSH terminals, Isaac Sim WebRTC client, browser |
| Remote Linux computer | Native Isaac Sim, ROS bridge, detector, viewer, fusion |
| Remote `~/mila-ros-env` | Pixi-managed ROS development tools and Python dependencies |
| Remote `~/MilaMonorepo` | Repository checkout, including scene and cone weights |
| Remote `~/mila-fusion-build` | Compiled fusion executable and tests |

Tailscale supplies access to the remote computer. WebRTC streams Isaac Sim's
interface. Camera images, detections, and clouds travel through ROS locally
on the remote computer; the laptop does not need a ROS installation.

The session used Ubuntu 26.04.1, native Isaac Sim 6.1.0-rc.26 under
`/opt/isaacsim`, and an RTX 5070 Ti. This records a working project smoke test,
not a claim that Ubuntu 26.04 is an officially supported Isaac Sim platform.

## Why Pixi was needed even though Isaac Sim includes ROS

Isaac Sim successfully loaded its bundled Jazzy libraries from
`/opt/isaacsim/exts/isaacsim.ros2.core/jazzy`. Those were enough for the
simulator's ROS bridge to publish sensor topics. They were not a complete
C++ development installation for building the external `mila_ros` executable.

Trying to build against the bundled tree exposed three problems:

- Adding its `lib` directory to `LD_LIBRARY_PATH` made system CMake load a
  bundled OpenSSL library incompatible with the system's libcurl
  (`OPENSSL_3.2.0 not found`).
- System Python could not find `ament_package`. Adding the bundled `rclpy`
  directory fixed that import, but did not supply the C++ development files.
- ROS CMake configurations exported missing include directories for `rclcpp`
  and other packages, and could not find `fastcdrConfig.cmake`.

Docker was installed but this account could not access its socket. Instead,
[Pixi/RoboStack](https://robostack.github.io/GettingStarted.html) supplied ROS,
headers, libraries, build tools, and Python dependencies in a separate user
workspace. Isaac Sim continues using its own launch environment.

Use a fresh SSH terminal for Pixi. Do not repeat the experimental
`ISAAC_ROS_PREFIX`, `LD_LIBRARY_PATH`, `PYTHONPATH`, or `CMAKE_PREFIX_PATH`
overrides pointing at Isaac Sim's bundled ROS. Those commands are not part
of this working setup. No `/opt/ros/humble/setup.bash` is needed here.

## 1. Connect and prepare the checkout

Connect Tailscale on the laptop once, then use a separate SSH session for each
long-running process below. Replace the user and address in this example with
your assigned remote account and the host's Tailscale IP:

```bash
# On the laptop:
tailscale status
ssh -A YOUR_USER@TAILSCALE_IP
```

`-A` forwards a local SSH agent for GitHub authentication if needed; the private
key stays on the laptop. `ssh -T git@github.com` only tests GitHub authentication
and exits; it does not open an interactive GitHub shell.

On the remote computer, clone if needed, then select the fusion branch:

```bash
cd ~
git clone git@github.com:PROVELab/MilaMonorepo.git
cd ~/MilaMonorepo
git fetch origin
git switch isaac-sim-fusion

git lfs install --local
git lfs pull --include="autonomous_drive_stack/simulation/isaac_sim/*.usd,autonomous_drive_stack/perception/*.pt"
```

Skip `git clone` if the checkout already exists. Git LFS must be installed
on the host; both USD files and the cone model must contain real asset data,
not small LFS pointer text. The Ouster submodule is not needed for the
simulation-only build below.

## 2. Create the ROS environment once

In a fresh remote SSH session:

```bash
curl -fsSL https://pixi.sh/install.sh | bash
export PATH="$HOME/.pixi/bin:$PATH"

pixi init ~/mila-ros-env \
  -c https://prefix.dev/robostack-jazzy \
  -c conda-forge
cd ~/mila-ros-env

pixi add ros-jazzy-ros-base ros-jazzy-vision-msgs \
  ros-jazzy-rmw-fastrtps-cpp \
  cmake ninja cxx-compiler eigen

pixi add --pypi ultralytics

pixi run python -c "import rclpy, torch, ultralytics, cv2, numpy; print('Detector dependencies OK'); print('CUDA available:', torch.cuda.is_available())"
```

Ultralytics brings in PyTorch, torchvision, OpenCV, and NumPy dependencies.
The detector chooses CUDA when PyTorch reports it available and otherwise
uses CPU. Keep the generated `pixi.toml` and `pixi.lock` to retain the resolved
package versions. On later sessions, reuse the environment with `pixi run`;
there is no need to recreate it or reinstall the dependencies.

All commands below use `--manifest-path` so they work from either the checkout
or the environment directory. An already active `pixi shell` is optional.

## 3. Build and test fusion once

From a remote SSH terminal:

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  cmake -S ~/MilaMonorepo/autonomous_drive_stack \
  -B ~/mila-fusion-build -G Ninja \
  -DMILA_BUILD_OUSTER=OFF -DMILA_BUILD_TESTS=ON

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  cmake --build ~/mila-fusion-build -j4

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ctest --test-dir ~/mila-fusion-build --output-on-failure
```

The compiler must support C++23. `MILA_BUILD_OUSTER=OFF` skips the physical
LiDAR driver and sensor configuration executable. The simulator supplies the
cloud directly. The tests exercise projection, association, and the three
camera transforms. Rebuild after pulling C++ changes.

## 4. Start the system: five SSH terminals

| Terminal | Process | Keep running? |
| --- | --- | --- |
| 1 | Isaac Sim streaming | Yes |
| 2 | Cone detector | Yes |
| 3 | Fusion node | Yes |
| 4 | Three-camera browser viewer | Yes, if viewing images |
| 5 | Topic inspection commands | As needed |

For each new ROS terminal (2–5), set these values before the commands below:

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

### Optional: open the five terminals from the laptop

After the one-time preparation in sections 1–3 is complete, a laptop-local
launcher can open the five recurring SSH sessions. It starts exactly the
processes documented below; it does not clone, install, build, open the USD,
or press Play in Isaac Sim.

```bash
mkdir -p ~/.config/mila-fusion
cp tools/fusion-terminals.conf.example ~/.config/mila-fusion/terminals.conf
# Edit terminals.conf: remote username, Tailscale host/IP, and ports.
# Remote paths default to /home/<REMOTE_USER>; override REMOTE_HOME if needed.
tools/launch_fusion_terminals.sh --config ~/.config/mila-fusion/terminals.conf
```

The launcher opens separate windows for Isaac Sim, detector, fusion, viewer,
and topic inspection. Run it from the laptop's checkout. It uses the normal
SSH password prompt when no key is available, then reuses that authenticated
connection for the five windows. SSH keys or `ssh-agent` are still recommended.
The private config is kept outside the checkout; do not add a password to it.

After the Path-Creation integration branch is deployed and `mila_object_grid`
is built on the 5070, set `ENABLE_OBJECT_GRID="true"` in the launcher config.
The launcher will then open a sixth remote SSH window for the live
Path-Creation object-grid ROS node. The optional browser process for its image
still runs separately on port 8766.

To include waypoint execution in the recurring launcher, also set
`ENABLE_PATH_PLANNING="true"` and point `REMOTE_WAYPOINTS_FILE` at the private
route YAML on the 5070. The launcher opens one additional terminal that runs
the waypoint manager, map-to-Ouster goal transformer, live planner, and the
port-8766 object-grid viewer together. No separate `run_5070` script is needed
for those runtime processes; `tools/rebuild_5070.sh` remains the build-only
script to run after C++ source changes.

For repeated private `rsync`-then-rebuild iterations, copy
`tools/rebuild_5070.sh` to the 5070 and run `bash rebuild_5070.sh` there. It
reconfigures `~/mila-fusion-build` with the remote Pixi manifest and rebuilds
`mila_ros` plus `mila_object_grid`; it does not run Git commands or synchronize
files. Set `MILA_RUN_TESTS=1` to run CTest afterward.

#### Optional: lane-overlay browser mode

The standard viewer is the cone-box mode. The existing lane prototype can also
run on the current scene's front camera without changing its source code. Lane
mode replaces the front image with the lane node's debug image while preserving
its source timestamp, so the existing browser viewer overlays both lane lines
and timestamp-matched YOLO cone boxes. Raw lane pixels are additionally sampled
into small 2-D boxes and passed to `mila_ros`; it associates them with the
projected LiDAR cloud using the same calibrated `Front_camera`-to-`Ouster`
projection used for cone boxes. The resulting `lane_point` objects and cones
therefore share `/fusion/detections` and appear together in the object grid.

This requires both the **detector** session (cones) and the **viewer** session
(which starts the lane node) to be running alongside **fusion** and the
optional **object-grid** session. The raw magenta pixels remain model output;
only samples with a nearby, time-matched LiDAR return become grid objects.
Default lane samples are 0.25 m square and are independent from the 1 m
minimum used for uncertain cone dimensions.

On the remote GPU once, install the external CLRerNet source and checkpoint:

```bash
~/.pixi/bin/pixi add --manifest-path ~/mila-ros-env/pixi.toml \
  ros-jazzy-nav-msgs ros-jazzy-visualization-msgs scipy

git clone https://github.com/DRTS-Lab-Edge-AI-Optimization/CLRerNet-CULane-GPU-Profiling.git \
  "$HOME/clrernet_pt"
curl -fL --retry 3 \
  https://github.com/hirotomusiker/CLRerNet/releases/download/v0.1.0/clrernet_culane_dla34_ema.pth \
  -o "$HOME/clrernet_pt/clrernet_culane_dla34_ema.pth"
```

Then set `VIEWER_MODE="lanes"` in the laptop config and launch as usual. The
fourth terminal starts the lane node and the browser viewer together. The front
tile at `http://TAILSCALE_IP:8765` shows magenta raw model detections. Other
colours and the published metric path use the lane node's currently unverified
camera-pose parameters, so they should not yet be treated as metric output.
Set `VIEWER_MODE="cones"` to restore the YOLO-box viewer.

### Terminal 1: native Isaac Sim streaming

In a fresh SSH session, outside the Pixi environment:

```bash
cd /opt/isaacsim
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ISAAC_STREAM_IP="$(tailscale ip -4)"

./isaac-sim.streaming.sh \
  --/exts/omni.kit.livestream.app/primaryStream/publicIp="$ISAAC_STREAM_IP" \
  --/exts/omni.kit.livestream.app/primaryStream/signalPort=47000 \
  --/exts/omni.kit.livestream.app/primaryStream/streamPort=47001
```

Leave the terminal running. Connect the laptop's WebRTC client to the remote
Tailscale IP, using signaling port `47000` (media port `47001`). These are the
custom ports used in this session, not assumed client defaults. The relevant
TCP signaling and UDP media traffic must be reachable through the host's
existing network/firewall configuration.

Inside the streamed Isaac Sim interface, choose **File → Open** and open:

```text
/home/YOUR_USER/MilaMonorepo/autonomous_drive_stack/simulation/isaac_sim/Prove_sim.usd
```

Replace `YOUR_USER` with the remote login. If the content browser starts at
`omniverse://`, replace that address with the remote filesystem directory
above, press Enter, and open `Prove_sim.usd`. Alternatively expand **My
Computer**, which refers to the remote Linux machine. Wait for assets to load
and press **Play**. The scene must remain playing for sensor updates.

### Terminal 5 first: verify simulator topics

Before starting detection, check sensor discovery:

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml ros2 topic list
```

Expect `/point_cloud`, `/laser_scan`, and both `image_raw` and `camera_info`
under each of `/camera/front`, `/camera/left`, and `/camera/right`.
The scene's ROS bridge must be enabled. If only one camera appears, press
**Stop**, then **Play**, wait for initialization, and check again. This resolved
the partial startup seen during the session. If topics remain missing, inspect
the Isaac Sim Console and the graphs under `/Graph/Ouster` and `/Graph/cameras`.

### Terminal 2: cone detector

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/perception
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  python detector_node.py --ros-args -p weights:=cone_v11m.pt
```

Use `cone_v11m.pt` explicitly. `launch_perception.py` currently starts the
model with its default `yolov8n.pt`, a general-purpose detector; it does not
forward a cone-weight override. Do not run the launcher alongside this
standalone detector, which would create competing detection publishers.

The periodic log reports incoming FPS and detections/second for each camera.
Nonzero FPS confirms image callbacks are running; zero detections can simply
mean there is no recognizable cone in the sensor view.

### Terminal 3: fusion

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml ~/mila-fusion-build/mila_ros
```

Fusion subscribes to the three detection topics, camera calibration topics,
and `/point_cloud`; it publishes `/fusion/detections`. It does not need the
physical Ouster reader. Without CameraInfo or a matching in-box point, it may
publish empty detection arrays.

### Terminal 4: browser viewer

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/perception
pixi run --manifest-path ~/mila-ros-env/pixi.toml python three_camera_viewer.py
```

Open `http://TAILSCALE_IP:8765` in the laptop browser. The viewer binds to all
interfaces; use the remote Tailscale IP rather than a LAN address such as
`192.168.x.x` printed by the launcher. If port 8765 is not reachable, create
an SSH tunnel from the laptop and open `http://localhost:8765`:

```bash
ssh -A -N -L 8765:127.0.0.1:8765 YOUR_USER@TAILSCALE_IP
```

This viewer shows actual left/front/right camera images with 2D boxes. The
WebRTC perspective viewport is a separate camera and can show objects that
none of the sensor cameras see. The viewer does not overlay LiDAR projections.

## 5. Verify 2D detection and 3D association

Move an existing cone into a sensor camera's view, a few meters from the car,
without changing the camera or LiDAR mounting transforms. Resume Play after
editing and confirm a box in the browser viewer. Use the corresponding topic
in terminal 5 (this example uses the right camera):

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ros2 topic echo /detections/right --once

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ros2 topic echo /fusion/detections --once
```

The 2D array should contain a label such as `yellow_cone`, confidence, and a
pixel bounding box. Its hypothesis pose can still be zero; that is not a
metric depth estimate. The 3D array should contain the label/confidence and
XYZ meters at `detections[].results[].pose.pose.position`, in frame `Ouster`.
`bbox.center.position` contains the same associated point.

`--once` prints one message and exits. Omit it to watch subsequent observations;
Ctrl+C stops the inspection command. Empty arrays are valid frames and do not
by themselves mean the node failed.

During the session, the right-camera cone produced approximately
`(-3.62, 2.02, -0.97)` m; after moving it into the front view, the observed
position was approximately `(-3.81, 0.13, -1.00)` m. This demonstrated changing
2D detections and associated LiDAR positions, not measured position accuracy.
Negative Z means below the LiDAR scan origin; vehicle forward in this scene
is approximately negative LiDAR X. All sizes/orientations are still unestimated.

For troubleshooting:

| Symptom | Check |
| --- | --- |
| No ROS topics | Scene playing, bridge enabled, matching domain and middleware |
| Only one camera visible in topic list | Stop/Play initialization, then graph/Console errors |
| `No module named torch` | Install Ultralytics through Pixi and use the same manifest |
| Zero 2D detections | Explicit cone weights and a clearly visible cone in a sensor image |
| Browser port already in use / duplicate boxes | Stop the old perception launcher before starting standalone nodes |
| 2D detections exist but fusion is empty | CameraInfo, frame IDs, cloud arrival, timestamp difference, and projected points inside box |
| Numbers stay unchanged in the terminal | Check whether the command used `--once`; move the object and inspect new messages |
| System CMake reports OpenSSL or missing ROS headers | Use a fresh Pixi session, not Isaac Sim's bundled development paths |

For later sessions, reuse steps 4–5; installation is one-time. Stop each node
with Ctrl+C when finished. Closing the terminal running Isaac Sim ends the
foreground streaming session.

## Inputs and association

- `/point_cloud`: `sensor_msgs/PointCloud2`, FLOAT32 `x`, `y`, `z` in meters.
- `/detections/{front,left,right}`: `vision_msgs/Detection2DArray`.
- `/camera/{front,left,right}/camera_info`: `sensor_msgs/CameraInfo`, required
  intrinsics from `K` at the same resolution as the detection images.

All input subscriptions use sensor data QoS (best effort). On each cloud:

1. Use the latest detection message for each camera, if its timestamp is
   within `max_time_difference` seconds of the cloud (default 0.5).
2. Wait for that camera's CameraInfo, then project finite points in front of that camera into image pixels.
3. For each labeled box, choose the projected point inside it nearest the
   box's pixel center. Skip boxes with no point.
4. Publish the combined three-camera results on `/fusion/detections`, including
   an empty array when nothing matches. No persistent map is maintained.

Input stamps must share the simulator's time domain. This uses message stamp
comparisons rather than the host clock. There is no timestamp history/search.

Parameters (ROS remapping also works):

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ~/mila-fusion-build/mila_ros --ros-args \
  -p lidar_topic:=/point_cloud \
  -p lidar_frame:=Ouster \
  -p output_topic:=/fusion/detections \
  -p max_time_difference:=0.5 \
  -p front.detections_topic:=/detections/front \
  -p front.camera_info_topic:=/camera/front/camera_info
```

Equivalent `left.*` and `right.*` topic parameters are available. The
`front.detection_frame`, `left.detection_frame`, and `right.detection_frame`
parameters default to the image frame IDs in the checked scene (table below).
These parameters validate labels; changing a label does not recalculate a
mounting transform.

## Output for path creation

See [the input contract and subscriber example](../pathCreation/README.md).
The message is `vision_msgs/Detection3DArray`, with original detector labels,
confidence, and associated XYZ in the incoming cloud frame. This is a stream
of object observations, not an ordered driving path.

### Guarded Isaac PhysX path following

For the calibrated PhysX Mila stage, the Script Editor helper
`tools/isaac_physx_path_follower.py` can follow the current local
`/path_creation/path`.  It uses low-speed pure pursuit and **starts disabled
with the brakes on**.  It will also brake automatically if localization is not
ready, the planner path is empty/stale, or its frame is not
`os1_lidar_link`.

Copy the helper to the Isaac machine, open the calibrated stage, press **Play**,
then run this exact Script Editor command:

```python
exec(compile(open(
    "/home/YOUR_USER/MilaMonorepo/autonomous_drive_stack/sensorFusion/tools/"
    "isaac_physx_path_follower.py"
).read(), "isaac_physx_path_follower.py", "exec"))
```

Click **ENABLE FOLLOW PATH** only after the object-grid viewer shows a current
green route.  **DISABLE / BRAKE** is the immediate stop control.  The separate
manual PhysX drive panel remains the correct tool for manual positioning.

The `Path-Creation` branch implements a C++ occupancy-grid/Hybrid A* library
without ROS subscriptions. A future adapter must turn these positions into
obstacle geometry, combine them with observed drivable boundaries, and supply
the rear-axle pose and goal. The linked input contract maps the actual planner
types; publishing this topic alone does not invoke the planner.

## Deliberate simplifications

- Mounting calibration is fixed to the checked scene asset; no live TF lookup
  or motion compensation between camera and cloud timestamps is performed.
- CameraInfo supplies pinhole intrinsics; image distortion is ignored.
- An associated LiDAR surface point is the object's estimated position; no
  clustering, ground removal, centroid/depth estimation, tracking, or camera
  overlap deduplication is performed. A point may match multiple boxes.
- Orientation is identity, bbox size and covariance are left at zero (unknown).
  IDs are empty. Consumers should use position, label, and confidence only.
- The old fake-point/threaded `LidarManager`/`FusionManager` and shared-memory
  prototype files remain for reference but are excluded from `mila_ros`.

## Verified Isaac Sim sensor frames

Calibration source: `simulation/isaac_sim/Prove_sim.usd`, Git LFS SHA256
`63acd1eadc139313fd3f87ea628525a8dd09f8ed313953ca0245263dc964963e`.
The matching `Sensor_Placement_Model.usd` hash is
`4d2afd9fd9d9314cf6258ddaf918787db9e38b973d052d2b9790ee77c46e7fc9`.
The scene is Z-up and meters, but `/Root/Car` has a 0.0254 unit conversion
from its inch-based CAD payload. The camera prims have additional uniform
scale 3; the LiDAR housing compensates the parent scale with 39.370079.

| Sensor | Prim | Image/cloud frame ID | CameraInfo frame ID |
| --- | --- | --- | --- |
| LiDAR scan origin | `/Root/Car/lidar/sensor` | `Ouster` | — |
| Front | `/Root/Car/cameras/Front` | `Front_camera` | `Front_camera` |
| Left | `/Root/Car/cameras/Left` | `left_camera` | `left_camera` |
| Right | `/Root/Car/cameras/Right` | `sim_camera` | `Right` |

The right camera's image and CameraInfo use different frame labels in the
scene. Fusion pairs intrinsics by camera topic, and validates detections
against the image frame (the detector copies the image header). No scene asset
was rewritten. Clouds with a frame different from `lidar_frame` are skipped.

NVIDIA defines the [LiDAR sensor axes](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/py/docs/source/generic_model_output/generic_model_output.html)
as +X forward, +Y left, +Z up in the **sensor's own axes**. That does not mean
the car drives along the LiDAR's +X. In this scene, `car_controls.py` moves
forward along negative car X; the front camera also looks approximately along
negative LiDAR X. The previous +X-facing camera assumption was incorrect.

For cameras, [USD axes are +X right, +Y up, -Z forward, while ROS optical axes
are +X right, +Y down, +Z forward](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/reference_material/reference_conventions.html).
`IsaacSimCalibration.hpp` computes metric LiDAR-to-optical transforms using
the authored camera quaternions and mounting translations. With `R_WC` and
`R_WL` mapping camera-USD and LiDAR coordinates into a common world orientation:

```text
D = diag(1, -1, -1)              # USD camera -> ROS optical
R_CL = D * transpose(R_WC) * R_WL
t_CL = D * transpose(R_WC) * (p_WL - p_WC)
p_camera_optical = R_CL * p_lidar + t_CL
```

Origins include parent scale and the sensor's 0.03622 m offset above the
LiDAR housing. Rotations exclude scale: points already use physical meters.
Camera origins relative to the actual LiDAR scan origin are:

| Camera | X (m) | Y (m) | Z (m) |
| --- | --- | --- | --- |
| Front | -0.535271 | 0.003068 | -0.152972 |
| Left | -0.445966 | -0.159011 | -0.152615 |
| Right | -0.484338 | 0.147769 | -0.159033 |

`mila_frame_tests` checks these metric origins, independently extracted USD
rotations, projection of each viewing axis to the image center, optical
right/down pixel signs, and behind-camera rejection for all three cameras.
The remote smoke test above exercised camera detections and associated cloud
positions in Isaac Sim. Position accuracy and other scene configurations remain
unvalidated.

To inspect a changed/running stage, add `sensorFusion/tools` to Isaac Sim's
Python path and run this in the Script Editor:

```python
import json, omni.usd
from inspect_isaac_frames import inspect_stage
print(json.dumps(inspect_stage(omni.usd.get_context().get_stage()), indent=2))
```

The tool also accepts a scene filename when run with a USD-enabled Python and
all referenced sensor assets available. Recalculate calibration after moving
sensors; frame names alone do not encode their poses.
