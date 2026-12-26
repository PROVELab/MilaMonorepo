# Perception

`detector_node.py` takes ROS camera images and publishes labelled 2D boxes
in the original image's pixel coordinates. Run this demo with one recorded
camera feed or with live Isaac Sim images. One front camera is enough to
exercise the detector. The full vehicle setup is in the
[Map.usda demo](../README.md#run-the-full-mapusda-demo).

## Setup

Use the lab's Jazzy Pixi workspace with `rclpy`, `sensor_msgs`,
`vision_msgs`, NumPy, PyTorch, and Ultralytics. Repeat the environment setup
in each terminal.

```bash
export REPO="$HOME/MilaLocalizationIntegration"
export ROS_WS="$HOME/mila-ros-integration"
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd "$ROS_WS"

pixi run python -c 'import rclpy, torch, ultralytics, cv2, numpy; print("CUDA available:", torch.cuda.is_available())'
test -s "$HOME/mila-weights/cone_v11m.pt"
```

Use `ROS_DOMAIN_ID=42` for an isolated replay. For live images, set the
domain and middleware to match Isaac Sim before starting the detector. The
lab Map demo uses domain `0` and Fast DDS. See the
[model provenance and recovery instructions](../simulation/ros_integration/README.md#setup)
if the cone weights are missing.

## Standalone demo

1. Start the detector in the first terminal. The explicit weights path selects
   the cone model used in the Map demo.

   ```bash
   pixi run python -u "$REPO/autonomous_drive_stack/perception/detector_node.py" \
     --ros-args -p "weights:=$HOME/mila-weights/cone_v11m.pt"
   ```

2. In a second terminal, replay a bag with raw images and at least one visible
   cone. For this front-only test, select only the front image topic.

   ```bash
   read -r -p "Absolute path to the camera bag directory: " CAMERA_BAG
   pixi run ros2 bag info "$CAMERA_BAG"
   pixi run ros2 bag play "$CAMERA_BAG" --loop --rate 0.5 \
     --topics /camera/front/image_raw
   ```

   For live testing, play the scene with its ROS bridge enabled and a visible
   cone in the front sensor view. Use the domain of the live publisher and
   skip bag playback.

3. Inspect the input and output in a third terminal.

   ```bash
   timeout --kill-after=2s 10s pixi run ros2 topic echo /camera/front/image_raw \
     --once --field header --qos-reliability best_effort
   pixi run ros2 topic info /detections/front --verbose
   timeout --kill-after=2s 15s pixi run ros2 topic echo /detections/front \
     --once --full-length --qos-reliability best_effort \
     --filter 'len(m.detections) > 0'
   ```

   Expect one detector publisher, nonzero front FPS in the detector log, and
   a `yellow_cone` box when a cone is visible. Check the class, confidence,
   pixel center, and pixel width and height. The output preserves the input
   image timestamp and frame ID. The hypothesis pose carries no metric depth.
   Empty arrays are valid results on frames where the model finds no object.

   Stop bag playback and the detector with **Ctrl+C**. Replay is sufficient
   to run this check without a running simulator, fusion node, or controller.

### Record a camera fixture

In the live camera domain, record several seconds with a cone visible.
Stop the recorder with **Ctrl+C** and use the printed bag path in step 2.
A bag containing only `/detections/front` and camera calibration cannot
rerun the model because it lacks the camera pixels.

```bash
mkdir -p "$HOME/mila-recordings"
CAMERA_BAG="$HOME/mila-recordings/perception_front_$(date +%Y%m%d_%H%M%S)"
pixi run ros2 bag record -s mcap -o "$CAMERA_BAG" --topics /camera/front/image_raw
```

## Debug the detector

| Symptom | Check |
| --- | --- |
| No front FPS or no image header | Run `pixi run ros2 topic info /camera/front/image_raw --verbose`. Check bridge playback or the bag's topic list, the ROS domain, and matching QoS. |
| FPS is nonzero but the intended cone has no box | Verify the cone weights loaded. Check the actual front sensor image, lighting, and whether the cone is cropped. The Isaac perspective viewport can show a different view. |
| Other cones are detected but the blocker is missing | Compare the reported `bbox.center.position`, `size_x`, and `size_y` with the target cone's image location. The bottom edge is `center_y + size_y / 2`. A box reaching the image bottom is clipped. |
| Duplicate output publishers | Run `pixi run ros2 topic info /detections/front --verbose`. Use one detector process per topic and stop any duplicate launcher. |
| Model file missing or Python import fails | Check the weights filename and that the environment check succeeds under the same `pixi run`. For a CPU smoke test, append `-p device:=cpu` to the detector's ROS arguments. |
| Detector logs an image decoding error | Check the image encoding. The node accepts `rgb8`, `bgr8`, `rgba8`, and `bgra8`. |
| Detector sees a cone but it does not appear in the grid | Use the [fusion guide](../sensorFusion/README.md) to check camera calibration, LiDAR association, and the 3D output. |

## Optional camera viewer

`three_camera_viewer.py` is a separate image subscriber that renders its own
generic YOLOv8n detections on port **8765**. Use the `/detections/*` topics to
verify output from the cone-weight detector.

```bash
pixi run python -u "$REPO/autonomous_drive_stack/perception/three_camera_viewer.py"
```

Forward lab port **8765** with VS Code Remote SSH or an SSH tunnel and open
`http://127.0.0.1:8765` on your laptop. The viewer binds all interfaces on
the lab machine. Stop it with **Ctrl+C**. The older
`launch_perception.py` starts the viewer and detector together with the
default model.
