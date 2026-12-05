#!/usr/bin/env python3
"""
Closed loop in Isaac Sim: Pure Pursuit (or MPC). (Oct 9 / Oct 20 deliverables.)

Thin by design. All the control logic lives in `mila_control`, which has no
Isaac imports and is tested against known analytic answers by tools/verify.py.
What is left here is the adapter:

    read pose -> rear axle -> controller.step() -> write physxVehicleController:*

Run run_openloop.py FIRST on the same stage; it prints the --pose-source,
--steer-sign and --enable-gravity flags to use here. From
autonomous_drive_stack/control:

    <isaac>/python.sh isaac/run_purepursuit.py --stage <stage.usda> --path straight
    <isaac>/python.sh isaac/run_purepursuit.py --stage <stage.usda> --path circle
    <isaac>/python.sh isaac/run_purepursuit.py --stage <stage.usda> --path-file plan.csv

Stock paths are built at the origin heading +x and then MOVED to start at the
car's spawn pose, so they work on any stage. A --path-file is used as given: it
must already be rear-axle points in the stage's world frame (header line x,y).

LIVE MODE follows whatever the planner publishes, swapping in each new path:

    <isaac>/python.sh isaac/run_purepursuit.py --stage <stage.usda> --follow-ros /planning/path
    <isaac>/python.sh isaac/run_purepursuit.py --stage <stage.usda> --follow-file plan_live.csv

An empty path means stop; a single pose means arrived; no new path for
--path-timeout-s also means stop. Paths in the world/map frame are used as
given. Paths in a sensor frame (the live planner publishes /path_creation/path
in the moving "Ouster" frame) are moved to world with the car pose at the
path's timestamp and the lidar's mounting pose (read from the stage). Live mode enables Isaac's ROS 2 bridge so the
stage's own graphs publish /ground_truth/pose for the planner.
"""

from __future__ import annotations

import argparse
import math
import os
import sys

parser = argparse.ArgumentParser(
    description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--stage", default=None)
parser.add_argument("--headless", action="store_true")
parser.add_argument("--list-vehicle", action="store_true")
parser.add_argument("--controller", choices=["pure_pursuit", "mpc"],
                    default="pure_pursuit")
parser.add_argument("--path", choices=["straight", "circle", "slalom", "figure_eight"],
                    default="straight")
parser.add_argument("--path-file", default=None,
                    help="CSV of x,y world-frame rear-axle points; overrides --path")
parser.add_argument("--speed", type=float, default=5.0, help="m/s target")
parser.add_argument("--duration-s", type=float, default=120.0)
parser.add_argument("--physics-dt", type=float, default=1.0 / 60.0)
parser.add_argument("--steer-sign", type=float, default=1.0)
parser.add_argument("--pose-source", choices=["usd", "physx"], default="usd",
                    help="use whatever run_openloop.py reported as updating")
parser.add_argument("--enable-gravity", action="store_true",
                    help="force gravity ON for the car (Map_manual ships with it off)")
parser.add_argument("--kp-throttle", type=float, default=0.15,
                    help="throttle per m/s of speed error")
parser.add_argument("--ki-throttle", type=float, default=0.05,
                    help="removes the steady-state speed shortfall of P-only")
parser.add_argument("--csv", default=None,
                    help="log rear-axle pose here, comparable with the bicycle-model run")
parser.add_argument("--follow-ros", default=None, metavar="TOPIC",
                    help="LIVE: follow nav_msgs/Path on TOPIC (e.g. /planning/path)")
parser.add_argument("--follow-file", default=None, metavar="FILE",
                    help="LIVE: follow an x,y CSV the planner rewrites (planner's path_file)")
parser.add_argument("--path-timeout-s", type=float, default=1.0,
                    help="LIVE: brake if no new path arrives for this long (wall clock)")
parser.add_argument("--stop-decel", type=float, default=1.5,
                    help="LIVE: m/s^2 used to slow down to a stop at the end of the path")
parser.add_argument("--sensor-mount", type=float, nargs=3, default=None, metavar=("X", "Y", "YAW_DEG"),
                    help="LIVE: pose of the path's frame (e.g. Ouster) in Mila_Root; "
                         "default: read the lidar prim from the stage")
parser.add_argument("--ros-bridge", action="store_true",
                    help="enable Isaac's ROS 2 bridge (automatic in live mode)")
parser.add_argument("--imu", action="store_true",
                    help="publish a real Isaac IMU on Mila_Root as /imu, for the "
                         "localization ESKF (made at runtime; see stage.add_imu_publisher)")
args = parser.parse_args()
LIVE = bool(args.follow_ros or args.follow_file)
if LIVE and args.controller != "pure_pursuit":
    parser.error("live mode supports --controller pure_pursuit only")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import stage as S                                                  # noqa: E402

try:
    STAGE_PATH = S.find_stage(args.stage)
except FileNotFoundError as e:
    print(e)
    sys.exit(1)
print(f"stage: {STAGE_PATH}")

_vehicle_usd = os.path.join(os.path.dirname(STAGE_PATH), "mila_vehicle.usd")
if os.path.exists(_vehicle_usd):
    _ok, _msg = S.check_lfs(_vehicle_usd)
    if not _ok:
        print(_msg)
        sys.exit(1)

import numpy as np                                                 # noqa: E402
from mila_control import path as P                                 # noqa: E402
from mila_control.vehicle import VehicleParams                     # noqa: E402

# Build the path and check feasibility BEFORE booting Isaac. If the reference
# demands a tighter turn than Mila can make, no controller can track it and the
# divergence is not a controller bug. Mila's R_min is 5.09 m. Sizes are kept
# small enough for an indoor map; anchoring to the spawn pose is a rigid move,
# so it cannot change this result.
VP = VehicleParams()
PATHS = {
    "straight": lambda: P.straight(30.0),
    "circle": lambda: P.circle(radius=8.0, turns=1.0),
    "slalom": lambda: P.slalom(60.0, 1.5, 25.0),
    "figure_eight": lambda: P.figure_eight(radius=30.0),
}
if LIVE:
    base_path, path_name = None, "live"
else:
    if args.path_file:
        _xy = np.loadtxt(args.path_file, delimiter=",", skiprows=1)
        base_path = P.Path.from_waypoints(_xy)
        path_name = os.path.basename(args.path_file)
    else:
        base_path = PATHS[args.path]()
        path_name = args.path
    feasible, msg = base_path.check_feasible(VP.wheel_base, VP.max_steer)
    print(f"path '{path_name}': {base_path.length:.1f} m, {msg}")
    if not feasible:
        print("REFUSING TO RUN: this path is not physically trackable by Mila.")
        sys.exit(1)

from isaacsim import SimulationApp                                 # noqa: E402

sim_app = SimulationApp({"headless": args.headless})

if LIVE or args.ros_bridge or args.imu:
    # Must be enabled BEFORE the stage opens, or the stage's ROS graphs (the
    # /ground_truth/pose publisher the planner needs) fail to initialise.
    from isaacsim.core.utils.extensions import enable_extension    # noqa: E402
    enable_extension("isaacsim.ros2.bridge")
    sim_app.update()


def rear_axle_pose():
    """Prim-origin pose from the stage, moved back to the rear axle."""
    x, y, yaw = S.get_pose(source=args.pose_source)
    d = S.ORIGIN_TO_REAR_AXLE
    return x - d * math.cos(yaw), y - d * math.sin(yaw), yaw


def make_controller(path):
    if args.controller == "mpc":
        from mila_control.mpc import MPC, MPCConfig
        return MPC(path, MPCConfig(wheel_base=VP.wheel_base,
                                   cg_to_rear_axle=VP.cg_to_rear_axle,
                                   max_steer=VP.max_steer))
    from mila_control.pure_pursuit import PurePursuit, PurePursuitConfig
    return PurePursuit(path, PurePursuitConfig(wheel_base=VP.wheel_base,
                                               cg_to_rear_axle=VP.cg_to_rear_axle,
                                               max_steer=VP.max_steer))


def brake_to_stop(world, prim, steer, seconds=5.0):
    """Full brake, steering held, until stopped, so the run ends parked."""
    for _ in range(int(seconds / args.physics_dt)):
        S.drive(prim, steer, accelerator=0.0, brake=1.0, steer_sign=args.steer_sign)
        world.step(render=not args.headless)


class PathSource:
    """Latest path from the planner, by ROS topic or by watched file.

    poll() returns None when nothing new arrived, else an (N, 2) array:
    N == 0 means stop, N == 1 means arrived, N >= 2 is a path to follow.
    """

    def __init__(self):
        import time
        self._time = time
        self.last_wall = None
        self._pending = None
        self._mtime = None
        self.node = None
        if args.follow_ros:
            try:
                import rclpy
                from nav_msgs.msg import Path as PathMsg
            except ImportError as e:
                raise SystemExit(
                    f"\ncannot import rclpy/nav_msgs inside Isaac ({e}).\n"
                    "Before launching, point Isaac at its bundled ROS 2 libraries:\n"
                    "  export ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp\n"
                    "  export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:<isaac>/exts/isaacsim.ros2.core/jazzy/lib\n"
                    "or use --follow-file with the planner's path_file parameter.")
            self._rclpy = rclpy
            if not rclpy.ok():
                rclpy.init()
            self.node = rclpy.create_node("mila_controls")
            self.node.create_subscription(PathMsg, args.follow_ros, self._on_msg, 10)
            print(f"following nav_msgs/Path on {args.follow_ros}")
        else:
            print(f"following path file {args.follow_file}")

    def _on_msg(self, msg):
        xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses],
                      dtype=float).reshape(-1, 2)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._pending = (xy, msg.header.frame_id, stamp)

    def poll(self):
        if self.node is not None:
            self._rclpy.spin_once(self.node, timeout_sec=0.0)
        else:
            try:
                m = os.stat(args.follow_file).st_mtime_ns
            except FileNotFoundError:
                m = None
            if m is not None and m != self._mtime:
                self._mtime = m
                try:
                    xy = np.loadtxt(args.follow_file, delimiter=",", skiprows=1, ndmin=2)
                    self._pending = (xy.reshape(-1, 2) if xy.size else np.zeros((0, 2)), "world", None)
                except ValueError:
                    pass                       # caught mid-write; next poll rereads
        out, self._pending = self._pending, None
        if out is not None:
            self.last_wall = self._time.monotonic()
        return out

    def stale(self):
        return (self.last_wall is None or
                self._time.monotonic() - self.last_wall > args.path_timeout_s)

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            if self._rclpy.ok():
                self._rclpy.shutdown()


def approach_speed(ctl) -> float:
    """Cruise speed, reduced so the car can stop at the end of the current
    path at --stop-decel. Live paths normally end ~10 m ahead and are replaced
    long before, so this only bites on the final approach to the goal."""
    p = ctl.path
    i = min(ctl.state.last_nearest, len(p.s) - 1)
    left = float(p.s[-1] - p.s[i]) - ctl.cfg.end_reached_m
    if left <= 0.0:
        return 0.0
    return min(args.speed, max(0.6, math.sqrt(2.0 * args.stop_decel * left)))


WORLD_FRAMES = ("", "world", "map", "odom")


class FrameMover:
    """Moves paths published in a car-mounted sensor frame into world.

    Keeps a short history of the Mila_Root pose against sim time, so a path is
    placed using where the car was when its sensor data was captured, not
    where it is now (the car moves ~0.5 m in 0.1 s at 5 m/s)."""

    def __init__(self):
        from collections import deque
        self.hist = deque(maxlen=600)                   # ~10 s at 60 Hz
        self.mount = None                               # looked up on first sensor-frame path
        self.warned = set()

    def _load_mount(self):
        if args.sensor_mount is not None:
            mx, my, myaw = args.sensor_mount
            self.mount = (mx, my, math.radians(myaw))
            src = "--sensor-mount"
        else:
            self.mount = S.relative_pose_2d(S.LIDAR_PRIM)
            src = "the stage's lidar prim"
        print(f"  sensor frame in Mila_Root (from {src}): x={self.mount[0]:+.3f} m "
              f"y={self.mount[1]:+.3f} m yaw={math.degrees(self.mount[2]):+.1f} deg")

    def record(self, sim_t, x, y, yaw):
        self.hist.append((sim_t, x, y, yaw))

    def to_world(self, xy, frame, stamp):
        if frame in WORLD_FRAMES or len(xy) == 0:
            return xy
        if frame not in self.warned:
            print(f"  paths arrive in frame '{frame}': moving them to world at their timestamps")
            self.warned.add(frame)
        if self.mount is None:
            self._load_mount()
        if stamp is None or not self.hist:
            t, x, y, yaw = self.hist[-1]
        else:
            t, x, y, yaw = min(self.hist, key=lambda h: abs(h[0] - stamp))
            if abs(t - stamp) > 0.5 and "skew" not in self.warned:
                print(f"  WARNING: path stamp {stamp:.2f} s is {t - stamp:+.2f} s from any pose "
                      "in the history; sim and ROS clocks may not match")
                self.warned.add("skew")
        mx, my, myaw = self.mount
        c, s = math.cos(yaw), math.sin(yaw)
        sx, sy, syaw = x + c * mx - s * my, y + s * mx + c * my, yaw + myaw   # sensor in world
        c2, s2 = math.cos(syaw), math.sin(syaw)
        return np.column_stack([sx + c2 * xy[:, 0] - s2 * xy[:, 1],
                                sy + s2 * xy[:, 0] + c2 * xy[:, 1]])


def run_live(world, prim) -> int:
    """Follow the planner: swap in each new path, brake when told to stop,
    when the path runs out, or when the planner goes quiet."""
    src = PathSource()
    mover = FrameMover() if args.follow_ros else None
    ctl = None
    mode, last_mode = "waiting", None
    prev, speed, speed_int, steer = None, 0.0, 0.0, 0.0
    n = int(args.duration_s / args.physics_dt)
    every = max(int(0.5 / args.physics_dt), 1)
    swaps, rows, errors = 0, [], []
    print(f"\nlive: target {args.speed:g} m/s, pose from {args.pose_source}, "
          f"stop if no path for {args.path_timeout_s:g} s")
    print(f"  {'t':>6} {'mode':>8} {'steer':>8} {'xte':>8} {'v':>6} {'x':>8} {'y':>8}")
    try:
        for i in range(n):
            t = i * args.physics_dt
            cx, cy, yaw = rear_axle_pose()
            if prev is not None:
                speed = math.hypot(cx - prev[0], cy - prev[1]) / args.physics_dt
            prev = (cx, cy)

            ox, oy, oyaw = S.get_pose(source=args.pose_source)
            sim_t = float(getattr(world, "current_time", t))
            if mover is not None:
                mover.record(sim_t, ox, oy, oyaw)

            got = src.poll()
            xy = None
            if got is not None:
                xy, frame, stamp = got
                if mover is not None:
                    xy = mover.to_world(xy, frame, stamp)
            if xy is not None:
                if len(xy) == 0:
                    mode = "stop"
                elif len(xy) == 1:
                    mode = "arrived"
                else:
                    try:
                        new_path = P.Path.from_waypoints(xy)
                    except ValueError:
                        new_path = None            # <2 distinct points: treat as arrived
                    if new_path is None:
                        mode = "arrived"
                    else:
                        if ctl is None:
                            ctl = make_controller(new_path)
                        else:
                            ctl.set_path(new_path)
                        swaps += 1
                        mode = "drive"
            if mode == "drive" and src.stale():
                mode = "stale"

            xte = float("nan")
            if mode == "drive":
                steer, dbg = ctl.step(cx, cy, yaw, speed, args.physics_dt)
                xte = dbg.cross_track
                if ctl.state.exhausted:
                    mode = "end"                    # path ran out; wait for the next one
            if mode == "drive":
                err = approach_speed(ctl) - speed
                speed_int = max(-5.0, min(5.0, speed_int + err * args.physics_dt))
                throttle = max(0.0, min(1.0, args.kp_throttle * err + args.ki_throttle * speed_int))
                brake = max(0.0, min(1.0, -args.kp_throttle * err)) if err < -0.5 else 0.0
                S.drive(prim, steer, accelerator=throttle, brake=brake, steer_sign=args.steer_sign)
                errors.append(xte)
            else:
                speed_int = 0.0
                S.drive(prim, steer, accelerator=0.0, brake=1.0, steer_sign=args.steer_sign)
            if mode == "end":
                mode = "drive"                      # re-armed: a fresh path resumes driving

            world.step(render=not args.headless)
            rows.append((t, cx, cy, yaw, speed, steer, xte))

            shown = "end" if (ctl is not None and ctl.state.exhausted and mode == "drive") else mode
            if shown != last_mode or i % every == 0:
                if shown != last_mode and shown in ("stop", "arrived", "stale"):
                    print(f"  -- {shown.upper()} at t={t:.1f} s --")
                print(f"  {t:>6.2f} {shown:>8} {math.degrees(steer):>7.2f}d {xte:>+8.3f} "
                      f"{speed:>6.2f} {cx:>8.2f} {cy:>8.2f}")
                last_mode = shown
    except KeyboardInterrupt:
        print("\nstopped by Ctrl+C")
    finally:
        src.close()

    print(f"\nlive run: {swaps} paths received")
    if errors:
        e = np.asarray(errors)
        print(f"cross-track error while driving: rms {np.sqrt(np.mean(e**2)):.3f} m | "
              f"max {np.max(np.abs(e)):.3f} m")
    if args.csv and rows:
        with open(args.csv, "w") as fh:
            fh.write("t,x_rear,y_rear,yaw,v,steer,xte\n")
            for r in rows:
                fh.write(",".join(f"{v:.6f}" for v in r) + "\n")
        print(f"wrote {args.csv} ({len(rows)} rows)")
    return 0


def main() -> int:
    world = S.open_stage(STAGE_PATH, args.physics_dt)
    if args.enable_gravity:
        S.set_gravity(True)
    if args.imu:
        print(f"IMU: {S.add_imu_publisher()} -> /imu")
    world.reset()

    prim = S.get_vehicle(list_only=args.list_vehicle)
    if prim is None:
        return 0 if args.list_vehicle else 1
    if LIVE:
        return run_live(world, prim)

    # Stock paths start at (0, 0) heading +x. Move them so they start at the
    # car's rear axle, pointing the way the car points. A path file is
    # already in world coordinates, so it is used as given.
    ax, ay, ayaw = rear_axle_pose()
    if args.path_file:
        path = base_path
    else:
        path = base_path.transformed(ax, ay, ayaw)
    print(f"car rear axle at ({ax:.2f}, {ay:.2f}), heading {math.degrees(ayaw):.1f} deg")
    print(f"path starts at ({path.xy[0, 0]:.2f}, {path.xy[0, 1]:.2f}), "
          f"ends at ({path.xy[-1, 0]:.2f}, {path.xy[-1, 1]:.2f})")

    ctl = make_controller(path)
    rows, errors = [], []
    prev, speed, speed_int, steer = None, 0.0, 0.0, 0.0
    n = int(args.duration_s / args.physics_dt)
    every = max(int(0.5 / args.physics_dt), 1)

    print(f"\ncontroller: {args.controller}, target {args.speed:g} m/s, "
          f"pose from {args.pose_source}")
    print(f"  {'t':>6} {'steer':>8} {'xte':>8} {'v':>6} {'x':>8} {'y':>8}")

    for i in range(n):
        t = i * args.physics_dt
        cx, cy, yaw = rear_axle_pose()

        # Speed by finite difference of position. Rear axle and prim origin
        # move at the same speed on a straight and nearly so in a turn.
        if prev is not None:
            speed = math.hypot(cx - prev[0], cy - prev[1]) / args.physics_dt
        prev = (cx, cy)

        steer, dbg = ctl.step(cx, cy, yaw, speed, args.physics_dt)

        st = getattr(ctl, "state", None)
        if getattr(st, "finished", False):
            print(f"\nreached the end of the path at t={t:.1f} s, braking")
            brake_to_stop(world, prim, steer)
            break
        if getattr(st, "exhausted", False):
            # The lookahead ran off the end. Normally that is ~ld (3 m) before
            # the end, which is about the braking distance at 5 m/s. If the
            # car is far from the end, it missed it, and holding the last
            # steering angle would drive it in a circle.
            to_end = math.hypot(path.xy[-1, 0] - cx, path.xy[-1, 1] - cy)
            if to_end <= ctl.lookahead_for_speed(speed) + 1.0:
                print(f"\nend of path {to_end:.1f} m ahead at t={t:.1f} s, braking")
            else:
                print(f"\nWARNING: path ran out with the car {to_end:.1f} m from its end "
                      f"(xte {dbg.cross_track:+.2f} m) at t={t:.1f} s, braking")
            brake_to_stop(world, prim, steer)
            break

        err = args.speed - speed
        speed_int = max(-5.0, min(5.0, speed_int + err * args.physics_dt))  # anti-windup
        throttle = max(0.0, min(1.0, args.kp_throttle * err + args.ki_throttle * speed_int))
        brake = max(0.0, min(1.0, -args.kp_throttle * err)) if err < -0.5 else 0.0
        S.drive(prim, steer, accelerator=throttle, brake=brake,
                steer_sign=args.steer_sign)

        world.step(render=not args.headless)

        xte = dbg.cross_track
        errors.append(xte)
        rows.append((t, cx, cy, yaw, speed, steer, xte))
        if i % every == 0:
            print(f"  {t:>6.2f} {math.degrees(steer):>7.2f}d {xte:>+8.3f} {speed:>6.2f} "
                  f"{cx:>8.2f} {cy:>8.2f}")
    else:
        print(f"\nstopped at --duration-s {args.duration_s:g} s without finishing the path")

    if errors:
        e = np.asarray(errors)
        print(f"\ncross-track error: rms {np.sqrt(np.mean(e**2)):.3f} m | "
              f"max {np.max(np.abs(e)):.3f} m | mean signed {np.mean(e):+.3f} m")
        print("Error growing from t=0 on --path straight = heading or anchoring wrong.\n"
              "Large SIGNED mean = corner-cutting or a wrong reference point.\n"
              "Near-zero signed mean with large rms = oscillation.\n"
              "Mirror-image tracking = wrong steer sign; rerun run_openloop.py.")

    if args.csv and rows:
        with open(args.csv, "w") as fh:
            fh.write("t,x_rear,y_rear,yaw,v,steer,xte\n")
            for r in rows:
                fh.write(",".join(f"{v:.6f}" for v in r) + "\n")
        print(f"wrote {args.csv} ({len(rows)} rows)")
    return 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    finally:
        sim_app.close()
    sys.exit(code)
