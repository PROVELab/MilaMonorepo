# Perception

YOLOv8 object detection + live web viewer for the PROVE sim.

## Quick start

For the remote Isaac Sim setup using a user-local ROS Jazzy environment, follow
the [Pixi setup and five-terminal workflow](../sensorFusion/README.md).
That workflow runs `detector_node.py` with the bundled `cone_v11m.pt` weights
and starts the viewer separately. The launcher below uses the default
general-purpose `yolov8n.pt` weights.

With Isaac Sim already running (see `../simulation/README.md`), on a Linux machine with ROS2 Humble on the same network:

```bash
source /opt/ros/humble/setup.bash
python3 launch_perception.py
```

Open the printed URL in a browser (e.g. `http://192.168.100.2:8765`). You'll see a 3-camera grid with YOLO bounding boxes live.

## What this does

- Subscribes to `/camera/{front,left,right}/image_raw` from Isaac Sim
- Runs YOLOv8n on each frame
- Publishes `vision_msgs/Detection2DArray` on `/detections/{front,left,right}`
- Serves a multipart-JPEG web stream on port **8765** showing the 3 feeds with YOLO boxes overlaid

## Prerequisites

- ROS2 Humble sourced
- Python 3.10+
- `pip install ultralytics opencv-python numpy`
- `sudo apt install ros-humble-vision-msgs`
- CUDA-capable GPU recommended (works on CPU, slow)

## Files

- `launch_perception.py` — **run this**; orchestrates the two nodes below
- `detector_node.py` — ROS2 node, YOLO → Detection2DArray per camera
- `three_camera_viewer.py` — web viewer, 3-cam grid + YOLO boxes, port 8765
- `yolov8n.pt` — YOLO weights (auto-downloaded on first run)
- `cone_v11m.pt` — cone detector weights; select with `--ros-args -p weights:=cone_v11m.pt`



## Topics summary

**Subscribes:**
- `/camera/{front,left,right}/image_raw`

**Publishes:**
- `/detections/{front,left,right}` (vision_msgs/Detection2DArray)

## Ports

- `8765` — web viewer. Binds to `0.0.0.0`, so reachable from any machine on your network.

## Connection to LiDAR and sensor fusion

The camera detector, Ouster LiDAR code, and C++ fusion code are separate
components. Their ROS 2 interface is defined by message types and topics:

| Producer | Message / topic | Consumer |
| --- | --- | --- |
| Camera image publisher | `sensor_msgs/Image` on `/camera/{front,left,right}/image_raw` | `detector_node.py` and `three_camera_viewer.py` |
| `detector_node.py` | `vision_msgs/Detection2DArray` on `/detections/{front,left,right}` | Viewer; `RosFusionNode` when constructed with these topic names |
| `../lidar/` `LidarNode` | `sensor_msgs/PointCloud2` on a caller-supplied topic | `RosFusionNode` when constructed with the same LiDAR topic |

The detector preserves the image timestamp and frame ID in its detection
messages. Bounding boxes use pixel center and size; `RosFusionNode` caches the
latest detection message for each camera and converts boxes to corner
coordinates when associating a cloud. Both components use best-effort
sensor QoS. The viewer matches images and detections by exact timestamp and
does not consume LiDAR data.

The C++ components now live beside `perception/`, with sources and headers in
`../lidar/{src,include/lidar}/` and
`../sensorFusion/{src,include/sensorFusion}/`. The stack's root CMake project
still defines the `mila_lidar`, `mila_projection`, and `mila_ros` targets.

### Current execution paths

- `launch_perception.py` starts the Python detector and viewer.
- `../src/main.cpp` queries the physical Ouster sensor configuration.
- The `mila_ros` executable starts and spins `RosFusionNode`, subscribing to
  Isaac Sim's `/point_cloud` and `/detections/{front,left,right}` by default.
- On each cloud, fusion projects points into each camera, picks the point
  nearest each detection box center from inside the box, and publishes a
  `vision_msgs/Detection3DArray` on `/fusion/detections`.
- Output retains labels/confidence and uses XYZ meters in the point cloud's
  frame, with its timestamp. Boxes with no matching point are omitted.
- The viewer still displays only camera images and 2D boxes.

See [fusion setup and limitations](../sensorFusion/README.md) and
[the path creation input contract](../pathCreation/README.md). The older
`LidarManager`, `FusionManager`, and `CameraSharedMemory` files are prototypes
and are not compiled into `mila_ros`.
