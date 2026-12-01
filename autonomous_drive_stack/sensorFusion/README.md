# Basic simulator fusion

`mila_ros` runs a single ROS 2 node, `fusion_node`. Start Isaac Sim and the
Python detector (`../perception/launch_perception.py`) separately.

From `autonomous_drive_stack/`, in a ROS 2 Humble environment with Eigen,
`rclcpp`, `sensor_msgs`, and `vision_msgs` installed:

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build-fusion -DMILA_BUILD_OUSTER=OFF -DMILA_BUILD_TESTS=ON
cmake --build build-fusion --target mila_ros mila_association_tests mila_frame_tests
ctest --test-dir build-fusion --output-on-failure
./build-fusion/mila_ros
```

The simulation build skips the physical Ouster SDK. Use a compiler supporting
C++23, as required by the stack's projection target.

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
./build-fusion/mila_ros --ros-args \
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
Runtime fusion still requires validation against images and clouds in Isaac Sim.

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
