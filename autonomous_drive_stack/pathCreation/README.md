# Path creation

This directory contains a dependency-free C++17 occupancy grid builder and
Hybrid A* planner. The builder converts observed boundaries and obstacle shapes
into a grid; the planner converts that grid, the vehicle's current pose, and a
goal into a forward-only path. They are independent of the raylib simulator and
can be linked into the stack as `prove_planner`.

The stack does not yet have perception, localization, or controls interfaces.
The example in `examples/planner_updates.cpp` shows the handoff using successive
map snapshots; it does not connect to real sensors or command a vehicle.

## Live fused-object grid (simulation diagnostic)

The main autonomy-stack build also provides `mila_object_grid`, a deliberately
small ROS 2 adapter for inspecting the live fusion output before connecting the
full planner. It subscribes to `/fusion/detections`
(`vision_msgs/msg/Detection3DArray`), projects each 3D box onto the XY plane in
the incoming frame, and publishes:

- `/path_creation/object_grid` (`nav_msgs/msg/OccupancyGrid`): free cells are
  `0`; cells touched by objects are `100`.
- `/path_creation/object_grid_image` (`sensor_msgs/msg/Image`, `bgr8`): a gray
  background with blue object footprints for easy visual inspection.

Fusion can publish zero dimensions when it has too few LiDAR points to estimate
an object's extent. The adapter clamps every finite cone/ordinary box dimension to
`minimum_object_dimension` (default `1.0` metre) before rasterizing it. This is
a conservative visualization/safety placeholder, not an object-size estimate.
Malformed positions, headers, or timestamps are discarded rather than causing
the complete frame to fail.

When the lane node is running, `mila_ros` samples raw lane pixels into small
2-D boxes and associates them to the same calibrated LiDAR projection used for
cones. It labels the resulting shared-frame detections `lane_point`; the grid
keeps those at `lane_object_dimension` (default `0.25` m) so each detected line
appears as a row of compact occupied cells rather than inflated 1 m boxes.

Build the main stack on the simulator host after installing `ros-jazzy-nav-msgs`
in the Pixi environment, then run the node in a new ROS terminal:

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ~/mila-fusion-build/mila_object_grid
```

The default grid is 30 m by 20 m in the fusion message frame (`Ouster` in the
current Isaac scene), with 0.25 m cells and origin `(-20, -10)`. Override its
geometry or the minimum footprint when needed:

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ~/mila-fusion-build/mila_object_grid --ros-args \
  -p minimum_object_dimension:=1.0 \
  -p lane_object_dimension:=0.25 \
  -p resolution:=0.25 -p grid_width:=120 -p grid_height:=80 \
  -p origin_x:=-20.0 -p origin_y:=-10.0
```

For a browser view on port 8766, start this separately on the simulator host:

```bash
cd ~/MilaMonorepo/autonomous_drive_stack/pathCreation
pixi run --manifest-path ~/mila-ros-env/pixi.toml python object_grid_viewer.py
```

Open `http://TAILSCALE_IP:8766` on the laptop. This grid contains only the
latest fused-object footprints; it does not yet establish road boundaries,
unknown space, vehicle pose, a destination, or a planned path. The canvas
viewer keeps only the latest `OccupancyGrid` state in memory and updates the
browser directly; unlike `planner_visualizer`, it does not generate or replay
an HTML file of test scenarios.

## Ordered waypoint goals

`mila_waypoint_goal_manager` subscribes to ready localization poses on
`/localization/pose` and publishes the current absolute waypoint as
`/path_creation/goal` (`geometry_msgs/PoseStamped`). Waypoints are one flat
`[x, y, yaw, ...]` array in ENU `map` metres/radians. Once localization is
within `arrival_radius_m` (default 3 m), it moves to the next waypoint; a
latched status and completion flag are published on
`/path_creation/waypoint_status` and `/path_creation/waypoint_status/complete`.

Copy `config/waypoints.example.yaml` to a route-specific file and edit the
array. Then run on the simulator host:

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ~/mila-fusion-build/mila_waypoint_goal_manager --ros-args \
  --params-file ~/MilaMonorepo/autonomous_drive_stack/pathCreation/config/waypoints.example.yaml
```

The waypoint manager deliberately publishes only a goal; it does not plan or
command the vehicle. `mila_map_goal_to_ouster` performs the required explicit,
timestamped transform from the absolute `map` goal into the current moving
`Ouster` frame. It uses the localized body yaw, the body-to-Ouster axis
rotation, and named LiDAR mounting-offset parameters; it is not a frame-label
change.

`mila_path_creation_live_planner` then consumes the current object grid and
`/path_creation/goal_ouster`, plans at each fresh grid update, and publishes
`nav_msgs/Path` on `/path_creation/path`. Run these on the simulator host:

```bash
pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ~/mila-fusion-build/mila_map_goal_to_ouster

pixi run --manifest-path ~/mila-ros-env/pixi.toml \
  ~/mila-fusion-build/mila_path_creation_live_planner
```

The 8766 object-grid viewer automatically draws the latest valid local plan in
green and the current transformed goal in bright green. It must be restarted
once after this update so it subscribes to the new path and goal topics.

The live planner defaults to treating the LiDAR origin as the rear axle and
uses a body-to-Ouster yaw of π, matching the current Isaac frame convention
(vehicle forward is approximately `-Ouster X`). Those are useful simulation
defaults only: set `rear_axle_*_ouster_*` and `lidar_*_body_m` from measured
mounting calibration before using this on a vehicle. The current grid is also
only a fused-object diagnostic with gray cells treated as free; it is not a
complete observed-road/safety map.

## Build and try it

From the repository root:

Mac:
```sh
cmake -S autonomous_drive_stack/pathCreation -B /tmp/prove-planner-build
cmake --build /tmp/prove-planner-build
ctest --test-dir /tmp/prove-planner-build --output-on-failure
/tmp/prove-planner-build/planner_updates_example
/tmp/prove-planner-build/destination_updates_example
/tmp/prove-planner-build/assumed_demo_example
/tmp/prove-planner-build/jitter_evaluation
```

If your on Windows: 
```sh
cmake -S autonomous_drive_stack/pathCreation -B build/prove-planner
cmake --build build/prove-planner --config Debug
ctest --test-dir build/prove-planner -C Debug --output-on-failure
.\build\prove-planner\Debug\planner_updates_example.exe
```

The standalone build does not need the Ouster SDK. The library is also added to
the main autonomy stack's CMake build.

## Path diagnostics

`prove/path_validation.hpp` supplies `validateArcPath` for the planner's
current piecewise-constant-curvature arcs. It checks finite values, cumulative
distance, arc geometry, steering consistency, and a configurable turning
radius (default 5.09 m). By default it rejects curvature jumps at arc joins,
including the initial transition. **Current turning paths generally fail this
check:** the planner does not yet generate curvature-continuous trajectories.
This validator is an explicit call; the planner and examples do not
automatically use it as a publication gate. It does not check collisions,
staleness, speed, the current steering state, or actuator feasibility.

For successive plans, pass the last accepted path as the final argument to
`plan` or `planToDestination`. `Config::previous_path_weight` defaults to zero.
A positive weight adds that weight times the RMS XY position difference, in
meters, to the Hybrid A* cost. `Config::previous_path_horizon_m` sets the
comparison distance ahead of the current rear axle and defaults to 5 m. The planner projects the current
pose onto the previous path and compares positions at equal arc distances over
the shared forward length. Both paths must be in the same time-aligned frame.
The penalty is skipped when the weight or horizon is zero, or when the previous
path has no usable forward overlap. This includes ambiguous projections and
projections more than 2 m from the current pose. The smoother also uses the RMS
penalty. Collision checks use the current grid for every candidate.

`prove/path_stability.hpp` supplies `measurePathStability` to compare successive
paths from the current rear-axle position. It reports mean and maximum lateral,
position, and heading changes over the requested forward distance, plus the
actual compared length. Use paths and pose in the same time-aligned frame;
comparisons near self-crossings can be ambiguous and are not a safety check. It
measures path change, but does not preserve, smooth, or select paths.

`jitter_evaluation` outputs CSV for 21 synthetic snapshots, perturbing one
obstacle by up to ±0.1 m in each horizontal coordinate and ±0.03 rad in yaw.
It uses a previous-path weight of 1.0 and reports planning time, search
expansions, and changes between successive paths over the first 5 m.
These are illustrative perturbations, not measured
sensor noise or a real-world safety test. Run the command above to reproduce it.
The example assumes a visible demo rectangle; it does not simulate occlusions,
vehicle tracking, or a live perception stream.

## Isaac Sim demo: assumed area

For a demo without boundary or visibility inputs, `prove/simulation.hpp` offers
`buildAssumedDemoGrid`. The caller chooses an axis-aligned rectangular grid; the
function assumes the whole interior is drivable and visible and marks the grid
perimeter and outside blocked. It then overlays the supplied 3D detections as
obstacles. This is an explicit simulation assumption, not a measurement of the
course or sensor coverage. Detections do not reveal occluded, missed, or
out-of-view objects, so this mode is not a substitute for a real drivable-area
and visibility source on the vehicle.

The standalone `assumed_demo_example` uses fabricated snapshots in an example
40 m by 12 m rectangle. It shows a straight local path and then a detour when an
obstacle is reported. Its rectangle, timing limits, vehicle dimensions, start,
goal, and 10 m horizon are examples to configure for the actual simulation.

For the simulated ROS integration, pass the configured grid geometry, a fresh
snapshot header, and converted detections to the demo builder:

```cpp
auto detections = prove::planning::fromVisionDetection3DArray(msg);
auto grid = prove::planning::buildAssumedDemoGrid(
    demo_area_geometry, planning_snapshot_header, detections, timing);
if (!grid.success) {
    // Clear the previously published path and request a stop.
    return;
}
auto result = prove::planning::planToDestination(
    grid.grid, current_rear_axle_pose, final_destination, local_horizon_m, config);
// Publish the result; clear/stop on no_path.
```

The configured rectangle, detection boxes, localization pose, and destination
must be in the same ground-aligned frame. Choose the rectangle to cover the
intended simulator course and vehicle footprint. Each fresh update rebuilds the
rectangle from scratch and assumes the detection list is complete, so an object
omitted from a later list is no longer blocked. A missing or stale message is
not a fresh empty list and must cause the integration to clear the path and
stop. Frame/timestamp checks still apply. The example does not connect to Isaac
Sim: ROS subscription, transforms, localization, and path publication still
need the team's topic and frame details.

## Visualize the test scenes

`examples/planner_visualizer.cpp` runs the real planner on the spatial test
scenarios and writes a single HTML file. It uses only the C++ standard library
and the existing planner; the viewer uses your browser's built-in canvas, with
no packages, network requests, or local server. Scene inputs are shared with
the tests in `tests/scenarios.hpp`.

From `MilaMonorepo` in Windows PowerShell (Visual Studio generator):

```powershell
cmake -S autonomous_drive_stack/pathCreation -B build/prove-planner
cmake --build build/prove-planner --config Debug
ctest --test-dir build/prove-planner -C Debug --output-on-failure
.\build\prove-planner\Debug\planner_visualizer.exe .\build\prove-planner\planner_visualizer.html
Start-Process .\build\prove-planner\planner_visualizer.html
```

With Ninja or Makefiles, the executable is directly inside `build/prove-planner`
instead of its `Debug` subfolder. On Linux/macOS, after the build above:

```sh
/tmp/prove-planner-build/planner_visualizer /tmp/planner_visualizer.html
# Open /tmp/planner_visualizer.html in your browser.
```

Choose a scene to inspect obstacles, unknown cells, detours, blocked routes,
vehicle overlap at the start, and grid rasterization of circles, polygons,
rotated boxes, and lane boundaries. Play or drag the sample slider to inspect
the vehicle body, safety margin, heading, steering, and curvature along the
returned path. Compare the detour scenes with and without smoothing. Playback
steps through path samples, not physical time or intermediate search states.
Grid-only cases do not run the planner; malformed-input tests have no spatial
scene. Re-run the executable after changing inputs or planner code.

The shared scenarios also include six harder static cases:

- Staggered parked cars requiring a route above one car and below the next.
- Construction clutter with a drum, angled barrier, and irregular debris.
- An offset approach through a 3.5 m gate between barriers.
- Ordered left/right lane boundaries forming an S bend, with a static drum.
- The same lane blocked by a barrier; planning must fail with an empty path.
- A goal straight ahead behind two 32 m walls. The first starts 30 m ahead and leaves an 8 m passage on the right. The second leaves an 8 m passage on the left.

These are synthetic scenes with illustrative dimensions. The lane edges define
the observed drivable corridor, so leaving that corridor is blocked. Successful
paths are checked for goal reach, bicycle-model consistency, steering limits,
and clearance of the full vehicle plus safety margin against occupied/unknown
cells and map edges. Intermediate arc poses are checked at intervals of at most
5 cm; this is a regression check, not a continuous collision proof. All six
cases appear in the visualizer and as separate CTest tests. To run only them:

```powershell
ctest --test-dir build/prove-planner -C Debug --output-on-failure -R "static_|lane_"
```

### 20 m visibility

The alternate visualizer and `visibility_20m_scenarios` test run every visualizer
scene with a 20 m radius around the current rear axle. Cells that extend outside
the radius are unknown. For driving scenes, the car follows the first 1.5 m of a
10 m local plan before replanning. The viewer shows the observed grid and current
local path at each update. The range model assumes visibility within the radius
and skips occlusion.

```powershell
ctest --test-dir build/prove-planner -C Release --output-on-failure -R "^visibility_20m_scenarios$"
.\build\prove-planner\Release\planner_visualizer.exe --visibility-20m .\build\prove-planner\planner_visualizer_20m.html
```

The `limited_perception_walls` test runs the two-wall scene by itself. The local
planner returns an empty path on the approach to the first wall. The tests check
that local paths stay in observed free space and that the simulated car stops
before the wall.

## Data contract

The grid builder, detection adapter, and planner are synchronous C++ components;
the caller owns scheduling and communication. The examples show handling both
successful and failed results. This repository does not yet contain a ROS
subscriber, TF integration, localization input, or a path publisher.

### Perception 3D detections

`prove/detections.hpp` accepts the fields in a ROS 2
[`vision_msgs/Detection3DArray`](https://github.com/ros-perception/vision_msgs/blob/ros2/vision_msgs/msg/Detection3DArray.msg).
`fromVisionDetection3DArray` copies the array and detection headers, box center,
orientation, dimensions, detection ID, and classification IDs/scores. The
collision geometry comes from `bbox`, **not** the class hypothesis pose. Every
valid detection is marked occupied, regardless of class, score, or an empty
classification list; ID and classification are retained as metadata only. The
hypothesis pose/covariance are not used as a bounding box or as an uncertainty
margin. Configure any extra margin based on a confirmed sensor error model.

`overlayDetections3D` projects all eight corners of every 3D box into the
ground plane and marks every touched cell occupied. The whole projected box is
considered an obstacle, including boxes above the road; there is no height or
class filtering. Vehicle dimensions and their safety margin are still checked
separately by the planner. Invalid dimensions, missing orientation, bad
timestamps, or frame mismatches fail the entire update with an empty grid.

The overlay must start from a separately supplied base grid containing the
verified course boundaries and known/unknown space. It only adds occupied
cells—it never turns unknown cells free. An empty detection array means no
boxes were reported, **not** that the area is known clear. Detection lists by
themselves do not provide road boundaries, visibility or occluded space, the
vehicle pose, or a final destination. The system must obtain those separately
and retain previously detected obstacles or mark areas unknown until new
evidence supports clearing them. This library does not track obstacle history.

All box headers, the array header, the base grid, the current rear-axle pose,
and the goal must use the same ground-aligned metric frame. The adapter rejects
different frame IDs and does not perform TF transforms. If detections are in a
sensor/optical frame, the integration must transform each complete 3D box using
the correct timestamp before calling the adapter—changing a frame label is not
a transform. The caller must configure `DetectionTiming` with the current time,
the permitted age, future tolerance, and snapshot skew, all using the same ROS
clock. The adapter checks each header against those limits, but the caller must
also reject out-of-order updates, detect missing messages, synchronize the grid
and localization, and stop controls when data or transforms are unavailable.

In a future ROS callback, after validating the base grid and obtaining a
same-frame, same-time localization snapshot and goal, the integration is:

```cpp
// msg is a vision_msgs::msg::Detection3DArray. Include
// <vision_msgs/msg/detection3_d_array.hpp> and "prove/detections.hpp".
auto detections = prove::planning::fromVisionDetection3DArray(msg);
auto update = prove::planning::overlayDetections3D(
    base_grid, planning_snapshot_header, detections, timing);
if (!update.success) {
    // Clear the previously published path and request a stop.
    return;
}
auto result = prove::planning::planToDestination(
    update.grid, rear_axle_pose, final_destination, local_horizon_m, config);
// Publish the new path/status, and clear/stop on no_path.
```

`planning_snapshot_header`, `timing`, `base_grid`, the pose, goal, horizon,
and config must come from the integration; there are no safe assumed topic names
or timing thresholds. The template can be used with generated ROS messages, but
the standalone tests use matching stand-ins and do not test a ROS subscription.

### Final destination and local paths

The optional `planToDestination` API accepts a fixed destination and makes a
local path toward it. Its horizon defaults to 10 m of path length, rounded up
to one motion primitive; configure it to fit within known observed space.
Replan on fresh updates with the same final destination transformed into the
current grid frame. `path_ready` provides waypoints, `destination_reached`
means the current pose is already within the goal tolerance, and `no_path`
requires clearing the path and stopping. Reaching the local path endpoint alone
is not final arrival. The example `destination_updates_example` simulates this
handoff; it does not simulate vehicle dynamics or connect to ROS.

This is not a global route planner. A local path can encounter a dead end or
fail where a route must initially move away from the destination. It never
creates a path through unknown cells. Coordinate final destination and local
route handling with the other teams before using this on the vehicle.

### From perception geometry to a grid

1. Transform boundary points, obstacle centers and sizes, the current pose and
   the goal into the same frame at compatible times. Both boundary lines must be
   ordered in the same travel direction. Call `closeCorridor(left, right)` to
   connect their endpoints and form a closed polygon. It does not extrapolate
   the boundaries. Invalid or crossing geometry causes failure.
2. Specify the grid's lower-left origin, width and height in cells, and
   resolution in meters per cell. The grid must cover the observed corridor and
   the full vehicle footprint; outside the grid is blocked.
3. Call `buildOccupancyGrid` with the corridor and the obstacle shapes. A box
   takes its center, full length, full width and yaw; its length points along
   yaw. Circles take a center and radius. Closed obstacle polygons are supported
   too. If orientation is unavailable, use a conservative circle large enough
   to contain the entire obstacle (for a rectangle, radius at least
   `hypot(length, width) / 2`) rather than guessing its yaw. Sizes must include
   the uncertainty needed to cover the physical obstacle.
4. If either build step fails, clear the previous path and signal controls to
   stop. Otherwise call `plan(map.grid, start, goal, config, active_path)` and send the
   result, including failures, to controls. See `examples/planner_updates.cpp`.

The builder marks cells touched by a boundary or obstacle occupied, cells
outside the polygon unknown, and the remaining cells inside it free. **This
assumes the whole corridor interior was observed and that the supplied obstacle
list is complete for that observation.** Boundary lines and detected objects
alone cannot establish that occluded or unobserved space is free. Perception
must supply sufficient coverage information; mark any unobserved cells unknown
before planning, or reject the snapshot if coverage is not available. The
straight end caps between boundary endpoints are an assumption about the
observed region, not detected boundaries. Do not use this corridor helper if they
would include unobserved or non-drivable space.

The builder rasterizes physical obstacles without adding the vehicle footprint;
the planner checks the footprint and safety margin separately. Rebuild the grid
for each accepted snapshot so old obstacle locations are not silently retained.

### Planner inputs and outputs

- Coordinates and distances are in meters, angles in radians, with +x forward
  and +y left in a right-handed frame. `start` is the rear axle pose. The map,
  start, goal and output must all use the same frame. If using a vehicle-local
  frame, transform every new map and goal to the frame at the snapshot time.
- The map is a complete, axis-aligned grid; `origin_x, origin_y` is the lower
  left corner of cell (0, 0), rows increase in +y and columns increase in +x,
  and `cells[row * width + column]` is the occupancy value. Values below zero
  are unknown and blocked; values at or above `occupied_threshold` are blocked.
  Outside the grid is blocked. The grid must mark obstacles and all
  non-drivable regions/boundaries as occupied, and unobserved regions as
  unknown. Do not treat missing observations as free space. A rotated map
  origin must be transformed/resampled before calling this planner.
- Provide an explicit goal pose in the map frame. The direct `plan` call ends
  within `goal_tolerance` of its position; heading is checked only when
  `require_goal_yaw` is enabled. `planToDestination` may return an intermediate
  local path first. Neither extends a path through unknown space, and the
  vehicle footprint must fit inside the observed map along the path.
- A successful result contains the rear-axle path sampled along bicycle-model
  arcs, including yaw, steering angle, curvature, and cumulative arc length
  `arc_length` in meters. Each point's steering and curvature describe the
  incoming arc. The first point is the rear-axle start pose, with zero arc length.
  Point spacing is variable and depends on grid resolution and curvature; use
  the supplied arc lengths rather than assuming constant spacing. The
  path is geometry only: it contains no speed, timing, acceleration, or stop
  command. Controls must agree on and implement a safe speed profile and path
  tracking behavior. The result may stop short of the exact goal by the allowed
  tolerance; it does not append an unchecked segment to the goal. If the start
  is already within the requested tolerance, the result contains only the start
  pose; controls should treat that as goal reached, not a driving trajectory.
- On any unsuccessful result the path is empty. The integration must replace
  or invalidate the previous path on failure and direct controls to stop; it
  must not continue using an old path just because replanning failed.

For continuous operation, take consistent timestamped map and rear-axle pose
snapshots, call the planner on each update or at an agreed rate, and publish
every result to controls. A production adapter still needs to attach frame IDs,
timestamps, sequence IDs and validity periods, discard stale/out-of-order
inputs and results, and make controls stop if updates stop arriving. If planning
runs asynchronously, an older result must not overwrite a newer snapshot. These
policies depend on the teams' transport and clock conventions and are not
implemented by this library. No update rate is guaranteed.

## Vehicle configuration and limits

The default 2.78 m wheelbase, 0.5 rad steering limit, and 5.09 m minimum turn
radius are based on the control team's reported simulation asset. The planner
enforces the stricter of the steering and radius limits. The default body is
3.377184 m long, 2.4384 m wide, and 2.063496 m tall. The rear-axle footprint
assumes equal front and rear overhangs. Height appears in the visualizer.
Collision checks use the horizontal footprint and a 0.35 m safety margin.
Before vehicle use, set wheelbase, steering limit, front and rear extents from
the rear axle, half-width, and safety margin to measured values. The rectangular
footprint is checked against occupied and unknown cells and the map edge along
sampled motion primitives. Tune the grid resolution and margin for sensor,
localization and discretization error. Validate both the map and the resulting
path in simulation and in controlled tests before using it on the vehicle.

The planner penalizes steering magnitude and changes in steering to discourage
unnecessary turns and abrupt reversals. By default it also smooths the steering
sequence after search, re-integrating bicycle-model arcs and checking the full
footprint and goal tolerance for every candidate. If no improvement passes the
checks it keeps the original path. `smooth_path` disables this step and
`smoothing_applied` reports whether a candidate was accepted; `cost` remains
the original search cost. It limits curvature using the steering
limit and wheelbase, but it does not impose steering rate, acceleration, jerk,
vehicle dynamics, or obstacle motion. The steering-change penalty is not a
physical steering-rate guarantee: the smoothed path can still have abrupt
steering changes and does not yet satisfy the controls team's requested
curvature continuity or 1.6 m transition at 6 m/s. Do not hand this path to
controls as a verified actuator-feasible trajectory. A speed profile and actuator limits are needed to determine
whether the car can follow it. The initial steering cost assumes zero
steering. Search is discretized, forward-only, and has
an expansion limit: failure does not prove no feasible path exists. It does not
perform a swept-volume proof between samples, and it is not a complete vehicle
safety system.
