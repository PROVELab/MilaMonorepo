# Pure pursuit

`pure_pursuit.py` computes steering from a reference path and a rear-axle pose.
`path.py` handles waypoint sampling and provides synthetic paths.
The [Isaac controller](../isaac_pure_pursuit.py) adds speed control, path and
pose freshness checks, and the connection to the simulator.

## Standalone steering demo

Run this on the lab machine from the Pixi workspace. The steering check needs
Python and NumPy. Isaac Sim and the ROS nodes can stay stopped.

```bash
cd "$HOME/mila-ros-integration"
SIM_ROS="$HOME/MilaLocalizationIntegration/autonomous_drive_stack/simulation/ros_integration"

PYTHONPATH="$SIM_ROS" pixi run python - <<'PY'
import math

from pursuit_branch.path import circle, straight
from pursuit_branch.pure_pursuit import PurePursuit, analytic_steer_for_radius

straight_steer, _ = PurePursuit(straight(length=12.0)).step(
    0.0, 0.0, 0.0, 0.50, 1.0
)
turn = PurePursuit(circle(radius=15.0, turns=0.25))
turn_steer, debug = turn.step(0.0, 0.0, 0.0, 0.50, 1.0)
expected = analytic_steer_for_radius(turn.cfg.wheel_base, 15.0)

assert abs(straight_steer) < 1e-9, straight_steer
assert abs(turn_steer - expected) < 1e-3, (turn_steer, expected)
assert debug.goal_xy is not None and debug.goal_xy[1] > 0.0, debug
print(f"Straight: {math.degrees(straight_steer):.2f} deg")
print(f"Left arc: {math.degrees(turn_steer):+.2f} deg")
PY
```

Expect `0.00 deg` on the straight and about `+10.50 deg` on the left arc
with the default 2.78 m wheelbase. The inputs to `step` are rear-axle X and Y
in metres, yaw in radians, speed in m/s, and time step in seconds.

## Standalone approach and braking check

Use the same shell. This imports the ROS adapter in the Jazzy Pixi environment
and calls its `track()` function directly with synthetic paths. It starts no
ROS node and sends no actuator commands.

```bash
PYTHONPATH="$SIM_ROS" pixi run python - <<'PY'
import numpy as np

from isaac_pure_pursuit import BRAKE, track
from pursuit_branch.path import straight
from pursuit_branch.pure_pursuit import PurePursuit, PurePursuitConfig

def check(length, x):
    controller = PurePursuit(
        straight(length=length), PurePursuitConfig(goal_tolerance=0.45)
    )
    controls, reason = track(controller, np.array([x, 0.0]), 0.0, 0.50, 0.50, 0.05)
    _, throttle, brake = controls
    print(f"Path {length:.2f} m, rear x={x:.2f} m: "
          f"throttle={throttle:.2f}, brake={brake:.2f} ({reason})")
    return controls, reason

long, _ = check(1.50, 0.0)
short, _ = check(0.75, 0.0)
end, reason = check(0.75, 0.40)
assert long[1] == 0.0 and long[2] == 0.0, long
assert short[1] == 0.0 and 0.0 < short[2] < 1.0, short
assert end == BRAKE and reason == "path end", (end, reason)
PY
```

At the same measured and requested speed of 0.50 m/s, the adapter commands
zero brake with 1.50 m left, about `0.07` brake with 0.75 m left, and full brake
once the car is 0.35 m from the end of that short path. These are control
outputs for the synthetic inputs. Vehicle motion is checked in the
[full Map demo and live browser viewer](../../../README.md).

## Debug path tracking

| Symptom | Check |
| --- | --- |
| Steering sign or turning radius looks wrong | Start with the straight and left-arc checks. Compare `steer_raw` with `steer_cmd` for limits, verify yaw is in radians, and confirm that pose and path refer to the same rear axle. |
| Cross-track error stays near zero during live replans | Compare the driven trail to the intended route. The moving planner may start every path at the current rear axle, which makes instantaneous cross-track error near zero even when the route changes. |
| Speed falls while a multi-pose path is still arriving | Compare remaining arc length with the time-aligned speed and brake. The adapter lowers its speed request as the path shortens. |
| `waiting for usable world path and pose` | Check the path frame and pose count. An empty path indicates no usable plan at that update. The Map planner's one-pose goal hold also clears tracking. Compare it with the logged fixed goal before calling the run complete. |
| `waiting for fresh path and advancing pose` | Compare pose and path timestamps in simulation time and check their arrival cadence. Watch for a stalled pose stream or a simulation reset, which can disarm the controller. |

With the integrated nodes running, inspect the subscribed topics and current
arm state from the lab Pixi workspace.

```bash
pixi run ros2 node info /isaac_pure_pursuit
pixi run ros2 param get /isaac_pure_pursuit armed
timeout --kill-after=2s 10s pixi run ros2 topic echo /planner/moving_path --once
timeout --kill-after=2s 10s pixi run ros2 topic echo \
  /localization/pose --once --qos-reliability best_effort
```
