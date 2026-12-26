# Camera–LiDAR fusion

`mila_ros` combines camera boxes, camera intrinsics, and LiDAR points into
3D observations. Start with the C++ association tests for an offline demo,
then use a recorded ROS bag to exercise the node without a live detector,
simulator, planner, or controller. The [full Map.usda demo](../README.md#run-the-full-mapusda-demo)
owns the integrated launch procedure.

## Build and run the offline checks

Use the lab's Jazzy Pixi workspace with a C++23 compiler, CMake, Ninja, Eigen,
`rclcpp`, and the ROS geometry, sensor, vision, and visualization messages.

```bash
export REPO="$HOME/MilaLocalizationIntegration"
export ROS_WS="$HOME/mila-ros-integration"
cd "$ROS_WS"

pixi run cmake -S "$REPO/autonomous_drive_stack/sensorFusion" \
  -B fusion-build-sparse-test -G Ninja -DCMAKE_BUILD_TYPE=Release -DMILA_BUILD_TESTS=ON &&
pixi run cmake --build fusion-build-sparse-test --parallel 2 &&
pixi run ctest --test-dir fusion-build-sparse-test --output-on-failure
```

Expect both `fusion.association` and `fusion.isaac_frames` to pass.
The association test covers projection, measured bounds, sparse returns,
and the floor-contact envelope. The frame test checks the camera transforms.
The standalone build uses ROS messages and needs no physical Ouster driver.

Use a fresh Pixi terminal if CMake reports missing ROS headers,
`ament_package`, `fastcdrConfig.cmake`, or an OpenSSL symbol error. Isaac's
bundled ROS bridge supplies simulator publishers. The external node build
uses Pixi's ROS development packages. Keep the Isaac-specific library and
Python path overrides out of the Pixi build terminal.

## Standalone ROS replay

Use a Map bag containing `/point_cloud`, `/detections/front`, and
`/camera/front/camera_info` with a visible cone and its LiDAR returns. A
front-only bag is enough. A bag containing only `/fusion/detections*`
is useful for inspecting previous output and lacks the inputs to rerun this
node. Start the node before playback so it can receive the camera calibration.

In **each replay terminal**, use the same isolated ROS domain.

```bash
export ROS_WS="$HOME/mila-ros-integration"
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd "$ROS_WS"
```

**Fusion terminal**

```bash
pixi run ./fusion-build-sparse-test/mila_ros --ros-args \
  -p calibration_scene:=Map \
  -p map_cone_sparse_bounds:=true \
  -p cloud_diagnostics:=true \
  -p output_topic:=/fusion/replay_detections
```

**Playback terminal**

```bash
read -r -p "Absolute path to the fusion input bag directory: " FUSION_BAG
pixi run ros2 bag info "$FUSION_BAG"

pixi run ros2 bag play "$FUSION_BAG" --rate 0.5 --topics \
  /point_cloud /detections/front /detections/left /detections/right \
  /camera/front/camera_info /camera/left/camera_info /camera/right/camera_info
```

**Inspection terminal**

```bash
timeout --kill-after=2s 15s pixi run ros2 topic echo /fusion/replay_detections \
  --once --full-length \
  --filter 'any(all(0 < n < float("inf") for n in (d.bbox.size.x, d.bbox.size.y, d.bbox.size.z)) for d in m.detections)'
```

Expect a `Detection3DArray` in frame `Ouster`, with a cone label and at least
one box with positive dimensions when the input provides enough returns.
The whole array is printed once a box passes the filter. Check the specific
box's XYZ center and size in meters against the cone you expected. An empty
array can be a valid frame. Stop the fusion node with **Ctrl+C** after replay.

### Capture a replay fixture

If a fixture is missing, record a short sample in the live setup with a cone
visible and `/point_cloud`, the detector topics, and `CameraInfo` arriving.
Use the live domain settings for capture. Keep the vehicle stationary during
the capture. The localization topic is useful for the optional footprint check.

```bash
mkdir -p "$HOME/mila-recordings"
FUSION_BAG="$HOME/mila-recordings/fusion_inputs_$(date +%Y%m%d_%H%M%S)"
pixi run ros2 bag record -s mcap -o "$FUSION_BAG" --topics \
  /point_cloud /detections/front /detections/left /detections/right \
  /camera/front/camera_info /camera/left/camera_info /camera/right/camera_info \
  /localization/pose
```

Stop the recorder with **Ctrl+C** after a few seconds. For a fusion-only
capture with no pose publisher, omit `/localization/pose`.

### Replay the Map footprint fallback

Use a bag with `/localization/pose` in `world` and the matching
`map_world.txt` written by
[`export_map_world.py`](../simulation/ros_integration/export_map_world.py)
for that stage and sensor mounting. The
[full demo setup](../README.md#start-isaac-at-the-stock-spawn) shows how to
export it. Run the pose from the bag; a live localizer is optional for this
check. Start replay from the beginning of a clip with some pose samples
before the observation of interest.

Replace the basic fusion command with:

```bash
MAP_FILE="$ROS_WS/map_world.txt"
pixi run ./fusion-build-sparse-test/mila_ros --ros-args \
  -p calibration_scene:=Map \
  -p map_cone_sparse_bounds:=true \
  -p left.min_detection_confidence:=0.37 \
  -p cloud_diagnostics:=true \
  -p output_topic:=/fusion/replay_detections \
  -p "map_unknown_bounds_file:=$MAP_FILE" \
  -p map_unknown_footprints_topic:=/fusion/replay_detections_footprints
```

Play the same inputs and add the recorded pose topic:

```bash
pixi run ros2 bag play "$FUSION_BAG" --rate 0.5 --topics \
  /point_cloud /detections/front /detections/left /detections/right \
  /camera/front/camera_info /camera/left/camera_info /camera/right/camera_info \
  /localization/pose
```

For a fixture with a sparse cone return, inspect the diagnostic array and
look for footprint markers beyond the batch reset marker. Match the outputs
by their **cloud stamp**, since different one-shot echoes can sample different
frames.

```bash
timeout --kill-after=2s 15s pixi run ros2 topic echo \
  /fusion/replay_detections_unknown_size --once --filter 'len(m.detections) > 0'

timeout --kill-after=2s 15s pixi run ros2 topic echo \
  /fusion/replay_detections_footprints --once --filter 'len(m.markers) > 1'
```

An unknown-size diagnostic records the initial sparse association.
`ground_contact>0` means the node used the narrower floor-contact region.
`bounded>0` with `ground_contact=0` can indicate a broader envelope. The
fallback uses Map's upright-cone and flat-floor assumptions and requires a
nearby timestamped pose for the cloud and the camera detection.

## Debug the input and output

Start with the three input streams for the camera of interest.

```bash
pixi run ros2 topic info /point_cloud --verbose
timeout --kill-after=2s 10s pixi run ros2 topic echo /point_cloud \
  --once --field header --qos-reliability best_effort
timeout --kill-after=2s 10s pixi run ros2 topic echo /camera/front/camera_info \
  --once --qos-reliability best_effort
timeout --kill-after=2s 10s pixi run ros2 topic echo /detections/front \
  --once --qos-reliability best_effort --filter 'len(m.detections) > 0'
```

| Symptom | Check |
| --- | --- |
| Fusion has no cloud callbacks | Confirm the publisher, ROS domain, and QoS. A reliable subscription needs a reliable publisher. The bare-node default is best effort. |
| Clouds arrive but there are no matched detections | Check `CameraInfo` dimensions and positive focal lengths, the detection frame ID, and shared simulation timestamps. By default the latest box must be within 0.5 s of the cloud. |
| Camera sees a cone but there is no 3D observation | Look for an in-box projected return and confirm the mounting calibration. A camera box can exist without a LiDAR return. |
| Box center is plausible but one dimension is zero | Check support in the cloud and the unknown-size diagnostics. A seed position alone carries no measured volume. |
| A footprint blocks an otherwise open route | Match the footprint and 3D array to the planner decision by cloud stamp. Inspect whether ordinary measured boxes or a world footprint cover the vehicle's route before tuning margins or the search budget. |
| `Cloud counters` reports skips | Compare received and published counts with callback time and stamp gaps. Skips count clouds received by the node without an output. Counts alone cannot measure losses before the callback. |

## Inputs and association

| Input | Use |
| --- | --- |
| `/point_cloud` | `sensor_msgs/PointCloud2` with FLOAT32 XYZ in meters. Cloud frame defaults to `Ouster`. |
| `/detections/{front,left,right}` | `vision_msgs/Detection2DArray` in source-image pixels. |
| `/camera/{front,left,right}/camera_info` | `sensor_msgs/CameraInfo` with intrinsics in `K` at the detection image resolution. |
| `/localization/pose` | Time-aligned `PoseStamped` in `world` for the optional Map envelope. |

Fusion uses the latest same-camera detection, projects finite positive-depth
LiDAR points into the image, and finds in-box support. The ordinary
association starts with the projected point nearest the box center, then
uses returns within the optical-depth tolerance to estimate axis-aligned
bounds. The Map sparse-cone option can try another measured group or
provide conservative bounds around a nearby pair of returns.

Detector labels and scores are preserved. The primary
`vision_msgs/Detection3DArray` uses the cloud frame. Box orientation is
identity, and IDs are empty. With the optional footprint mode, a bounded
unknown may instead appear as a same-stamp world polygon. An observation
that remains unresolved can still appear in the main array with no usable
volume. The [planner contract](../pathCreation/README.md) describes how
geometry is converted to occupied cells.

The node has no live TF lookup, lens-distortion correction, object tracking,
or camera-overlap deduplication. The Map envelope accounts for pose stamps
when placing uncertainty footprints. The ordinary camera–LiDAR projection
uses the scene's fixed extrinsics.

Common ROS parameters include `lidar_topic`, `lidar_frame`,
`output_topic`, `cloud_reliability`, `max_time_difference`,
`dimension_depth_tolerance`, and `min_dimension_points`. Camera-specific
overrides include `front.detections_topic`, `front.camera_info_topic`,
`front.detection_frame`, and `front.min_detection_confidence`. The
`left.*` and `right.*` equivalents are available. A frame-label override
does not update the calibration.

## Sensor frames

For the stock Map stage, the default detection frames are `Front_camera`,
`left_camera`, and `Right`. The cloud uses `Ouster`, with forward
approximately along positive LiDAR X. Fusion selects the camera intrinsics
by camera topic. It validates the detection frame copied from the image
header. See [IsaacSimCalibration.hpp](include/sensorFusion/IsaacSimCalibration.hpp)
for the Map extrinsics.

### Earlier Prove_sim.usd calibration reference

These measurements describe the earlier `Prove_sim` calibration. Use `calibration_scene:=Map` for the stock Map demo.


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
The earlier remote smoke test exercised camera detections and associated cloud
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
