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
args = parser.parse_args()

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


def main() -> int:
    world = S.open_stage(STAGE_PATH, args.physics_dt)
    if args.enable_gravity:
        S.set_gravity(True)
    world.reset()

    prim = S.get_vehicle(list_only=args.list_vehicle)
    if prim is None:
        return 0 if args.list_vehicle else 1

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
