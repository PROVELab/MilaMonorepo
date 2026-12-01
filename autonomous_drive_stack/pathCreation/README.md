# Fusion input for path creation

This checkout contains a placeholder for the planner. The implementation is on
[`Path-Creation`](https://github.com/PROVELab/MilaMonorepo/tree/Path-Creation/autonomous_drive_stack/pathCreation),
inspected at commit `3785b9fc44aa635746302cdf8051768d4bf737bb`.
It exposes synchronous C++ grid-building and planning functions, with no ROS
subscriber or perception adapter. Its example uses synthetic snapshots.

Fusion publishes `/fusion/detections` (`vision_msgs/msg/Detection3DArray`) as
an intermediate object-observation stream. It is not a direct input to that
planner library. A ROS adapter can subscribe with reliable, volatile QoS and
depth 10 (or sensor QoS for best-effort delivery) and convert the observations
to the types described below.

For every `msg.detections` entry:

| Field | Meaning |
| --- | --- |
| `msg.header.frame_id` | Coordinate frame of all positions: copied from the point cloud |
| `msg.header.stamp` | Cloud acquisition timestamp |
| `detection.results[0].hypothesis.class_id` | Detector label string, preserved verbatim |
| `detection.results[0].hypothesis.score` | Original detector confidence, not a depth confidence |
| `detection.results[0].pose.pose.position.{x,y,z}` | Associated LiDAR point in meters |
| `detection.bbox.center.position` | Same estimated position |

Minimal callback for a Python ROS 2 path creation node:

```python
from vision_msgs.msg import Detection3DArray

# Inside your Node.__init__:
self.fusion_sub = self.create_subscription(
    Detection3DArray, '/fusion/detections', self.on_objects, 10)

# Method on that Node:
def on_objects(self, msg):
    objects = []
    for detection in msg.detections:
        if not detection.results:
            continue
        result = detection.results[0]
        p = result.pose.pose.position
        objects.append((result.hypothesis.class_id,
                        result.hypothesis.score, p.x, p.y, p.z))
    # Replace the previous observation set with objects, including when empty.
    # Pass objects plus msg.header to your planning code here.
```

The callback above only extracts observations; it does not call the C++ planner.

## Mapping to the Path-Creation branch

The inspected headers are `include/prove/grid_builder.hpp` and
`include/prove/planner.hpp` on that branch. The processing chain is:

```text
Fusion Detection3DArray + transforms + physical obstacle sizes
    -> vector<prove::planning::CircleObstacle>
Ordered left/right boundaries -> closeCorridor(left, right)
GridGeometry + corridor polygon + obstacles -> buildOccupancyGrid(...)
OccupancyGrid + rear-axle Pose + goal Pose + Config -> plan(...)
```

`CircleObstacle` holds `Point2 center` and a positive `double radius`. After
transforming each fused position into the common planning frame, use its XY
for the center and supply a configured physical radius/uncertainty allowance.
Fusion does not estimate object extent; its zero bbox sizes must not become
zero-radius obstacles. The planner accepts oriented boxes and polygons too,
but fusion currently provides neither dimensions nor estimated yaw.

The planner also needs inputs not supplied by this fusion prototype:

- A valid closed drivable polygon, or ordered left/right boundary lines
  (at least two points each) passed to `closeCorridor`.
- Grid dimensions, resolution, and origin (`GridGeometry`).
- Observed-space coverage. The builder assumes the polygon interior is
  observed and the obstacle list complete; unobserved cells must be marked
  unknown before planning. Detection boxes cannot establish free space.
- The current rear-axle pose and an explicit goal, in the same frame and at
  compatible times as the geometry. A LiDAR origin is not the rear axle.

`buildOccupancyGrid` returns a grid consumed by `plan(grid, start, goal, config)`.
The planner's `Result` contains success/reason and a vector of path points with
pose, steering, and curvature. It has no ROS transport, speed profile, or control
commands. Its update example clears the previous path on failed map builds or
planning. This branch inspection does not merge that library or implement its
ROS adapter here.

These are unordered, untracked observations. No fixed cone label/color mapping
is imposed; use the strings emitted by the chosen detector weights. Positions
are not in a world/map frame: transform them using `header.frame_id` if the
planner requires a different frame. Bbox size, orientation, and covariance are
not estimates. Duplicates and inaccurate associations are possible; see
[the fusion assumptions](../sensorFusion/README.md#deliberate-simplifications).
