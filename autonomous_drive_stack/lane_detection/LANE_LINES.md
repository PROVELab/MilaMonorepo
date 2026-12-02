# Lane lines topic (`lane_lines/v1`)

The lane detection node (CLRerNet) publishes the lane lines it finds in each camera image.
Sensor fusion subscribes to this topic to build a top-down view of the lines.

## Topics

| Camera | Topic | Type |
|---|---|---|
| Front | `/front/lane_clr/lines` | `std_msgs/String` (JSON) |
| Left  | `/left/lane_clr/lines`  | `std_msgs/String` (JSON) |
| Right | `/right/lane_clr/lines` | `std_msgs/String` (JSON) |

One message per processed camera image (about 10 Hz per camera).

## What a message looks like

```json
{
  "schema": "lane_lines/v1",
  "source": "clrernet_pt",
  "camera": "front",
  "frame_id": "Front_01",
  "stamp": {"sec": 12, "nanosec": 345000000},
  "image": {"width": 1280, "height": 934},
  "intrinsics": {"fx": 370.1, "fy": 370.1, "cx": 640.0, "cy": 467.0},
  "camera_pose_base_link": {"x": 0.0, "y": 0.0, "z": 1.23, "yaw_deg": 0.0, "pitch_deg": 10.0},
  "held": false,
  "lanes": [
    {
      "id": 0,
      "role": "left",
      "score": 0.93,
      "pixels":    [[963.2, 930.8], [947.0, 907.4], "... 20 points"],
      "ground_xy": [[2.03, -0.97],  [2.31, -0.95],  "... 20 points (or null)"]
    }
  ]
}
```

(A full real example is in `lane_lines_sample.json`.)

## Field meanings

| Field | Meaning |
|---|---|
| `stamp` | Time of the camera image these lines came from. Use it to match with other sensors. |
| `image.width/height` | Size of the image the pixel coordinates refer to. |
| `intrinsics` | Camera matrix of that image (fx, fy, cx, cy in pixels). |
| `camera_pose_base_link` | Where the camera is mounted: x forward, y left, z up (metres); `yaw_deg` + = turned left, `pitch_deg` + = tilted down. |
| `held` | `true` = detection was lost this frame, these are the last good lines repeated. |
| `lanes[].id` | Index of the line in this message (not stable across messages). |
| `lanes[].role` | `left` / `right` = the car's own lane edges, `other` = any other line. |
| `lanes[].score` | Model confidence 0..1 (`null` if the detector has none). |
| `lanes[].pixels` | 20 points evenly spaced along the line, `[u, v]` in pixels: u = column from the left, v = row from the top. Connecting them in order recreates the line (< 0.5 px error even on tight curves). |
| `lanes[].ground_xy` | The same 20 points on a flat ground plane in `base_link` metres (x forward, y left). `null` for a point at/above the horizon. Ready for a top-down view. |

## Reading it in Python

```python
import json
from std_msgs.msg import String

def on_lines(msg):
    data = json.loads(msg.data)
    for lane in data["lanes"]:
        pixels = lane["pixels"]                                   # [[u, v], ...]
        ground = [p for p in lane["ground_xy"] if p is not None]  # [[x, y], ...] metres
        ...

node.create_subscription(String, "/front/lane_clr/lines", on_lines, 10)
```

`lane_lines_listener.py` is a complete working example: it subscribes, prints a summary, and publishes a
top-down view image on `/<camera>/lane_clr/bev`.

## Running it

On the sim machine (ROS 2 Jazzy, `ROS_DOMAIN_ID=37`):

```bash
~/lane/run_lanesv2.sh front                                            # lane node, front camera
python3 lane_lines_listener.py --ros-args -r __ns:=/front              # example listener
```

## Notes

- `ground_xy` assumes flat ground and the camera pose above. If the pose is wrong, the metres are wrong
  (the pixels are still right).
- The number of points per line can be changed with the node parameter `lines.points_per_lane`.
- This is a prototype format (JSON on `std_msgs/String`). Once it's agreed, it can move to a proper
  custom message (`LaneLines.msg`) in the repo's interfaces package.
