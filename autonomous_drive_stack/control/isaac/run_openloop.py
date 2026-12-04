#!/usr/bin/env python3
"""
Open loop: a car turning back and forth, no controller. (Oct 4 deliverable.)

Steering is a sine wave in time. No path, no feedback: the command depends only
on the clock. It answers three questions before any controller is worth running:

  1. Does the car move?        (throttle reaches the wheels, tyres have grip)
  2. Does the pose update?     (USD write-back vs. PhysX, see stage.get_pose)
  3. Is the steering sign right? (+steer must turn the car LEFT, i.e. CCW)

RUN THIS FIRST on a new machine or stage. From autonomous_drive_stack/control:

    <isaac>/python.sh isaac/run_openloop.py --list-vehicle --stage <stage.usda>
    <isaac>/python.sh isaac/run_openloop.py --stage <stage.usda>

On Map_manual.usda, add --enable-gravity: that stage disables gravity on the car.
"""

from __future__ import annotations

import argparse
import math
import os
import sys

parser = argparse.ArgumentParser(
    description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("--stage", default=None,
                    help="path to the .usda stage (auto-detected if omitted)")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--list-vehicle", action="store_true",
                    help="print the vehicle prim's physx attributes and exit")
parser.add_argument("--amplitude-deg", type=float, default=18.0)
parser.add_argument("--period-s", type=float, default=6.0)
parser.add_argument("--throttle", type=float, default=0.25,
                    help="accelerator, 0..1 (PhysX takes throttle, not m/s)")
parser.add_argument("--duration-s", type=float, default=30.0)
parser.add_argument("--physics-dt", type=float, default=1.0 / 60.0)
parser.add_argument("--steer-sign", type=float, default=1.0,
                    help="flip to -1 if the car steers the wrong way")
parser.add_argument("--enable-gravity", action="store_true",
                    help="force gravity ON for the car (Map_manual ships with it off)")
args = parser.parse_args()

# Resolve the stage BEFORE booting Isaac: a clear file-not-found beats a
# 30-second Kit startup followed by an obscure USD error.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stage as S                                                  # noqa: E402

try:
    STAGE_PATH = S.find_stage(args.stage)
except FileNotFoundError as e:
    print(e)
    sys.exit(1)
print(f"stage: {STAGE_PATH}")

# The vehicle the stage sublayers is LFS-tracked. Catch an un-pulled pointer
# here instead of as an obscure USD parse error after Kit boots.
_vehicle_usd = os.path.join(os.path.dirname(STAGE_PATH), "mila_vehicle.usd")
if os.path.exists(_vehicle_usd):
    _ok, _msg = S.check_lfs(_vehicle_usd)
    if not _ok:
        print(_msg)
        sys.exit(1)

from isaacsim import SimulationApp                                 # noqa: E402

sim_app = SimulationApp({"headless": args.headless})


def both_poses():
    """Pose from USD and from PhysX. Either may fail; return None for that one."""
    out = {}
    for src in ("usd", "physx"):
        try:
            out[src] = S.get_pose(source=src)
        except Exception as e:                                     # noqa: BLE001
            out[src] = None
            print(f"  (pose source '{src}' unavailable: {e})")
    return out


def main() -> int:
    world = S.open_stage(STAGE_PATH, args.physics_dt)
    if args.enable_gravity:
        S.set_gravity(True)
    world.reset()                      # physics must initialise before querying

    prim = S.get_vehicle(list_only=args.list_vehicle)
    if prim is None:
        return 0 if args.list_vehicle else 1

    amp = math.radians(args.amplitude_deg)
    n = int(args.duration_s / args.physics_dt)

    start = both_poses()
    print("\nstart pose (prim origin):")
    for src, p in start.items():
        if p:
            print(f"  {src:>5}: x={p[0]:.2f} y={p[1]:.2f} yaw={math.degrees(p[2]):.1f} deg")

    # Heading change is judged from whichever source actually moves; use PhysX
    # if it is available, since it does not depend on USD write-back.
    track = "physx" if start.get("physx") else "usd"
    prev_yaw = start[track][2]
    # Steering sign: correlate the command with the yaw RATE. Positive means
    # +steer turned the car left. A test on the heading itself would depend on
    # speed, and the car accelerates from rest during this run.
    sign_corr = 0.0
    total_turn = 0.0

    print(f"\nopen loop: +/-{args.amplitude_deg:g} deg, {args.period_s:g} s period, "
          f"throttle {args.throttle:g}, {args.duration_s:g} s  (pose: {track})")
    print(f"  {'t':>6} {'steer_cmd':>10} {'norm':>7} {'x':>8} {'y':>8} {'yaw':>8}")

    for i in range(n):
        t = i * args.physics_dt
        steer = amp * math.sin(2.0 * math.pi * t / args.period_s)
        norm = S.drive(prim, steer, accelerator=args.throttle,
                       steer_sign=args.steer_sign)
        world.step(render=not args.headless)

        x, y, yaw = S.get_pose(source=track)
        dyaw = math.atan2(math.sin(yaw - prev_yaw), math.cos(yaw - prev_yaw))
        prev_yaw = yaw
        sign_corr += steer * dyaw
        total_turn += abs(dyaw)

        if i % max(int(0.5 / args.physics_dt), 1) == 0:
            print(f"  {t:>6.2f} {math.degrees(steer):>9.2f}d {norm:>7.3f} "
                  f"{x:>8.2f} {y:>8.2f} {math.degrees(yaw):>7.1f}d")

    end = both_poses()
    print("\ndistance moved, by pose source:")
    moved = {}
    for src in ("usd", "physx"):
        if start.get(src) and end.get(src):
            moved[src] = math.hypot(end[src][0] - start[src][0],
                                    end[src][1] - start[src][1])
            print(f"  {src:>5}: {moved[src]:.2f} m")

    # ---- 1 + 2: did it move, and which pose source sees it? ----------------
    if max(moved.values(), default=0.0) < 1.0:
        print("\nFAIL: the car barely moved by any pose source.\n"
              "On Map_manual, rerun with --enable-gravity (gravity is off on the\n"
              "car, so the tyres have no grip). Otherwise check the throttle and\n"
              "that --list-vehicle shows the physxVehicleController attributes.")
        return 1
    if "usd" in moved and moved["usd"] >= 1.0:
        pose_flag = "--pose-source usd   (the default)"
    elif "usd" in moved:
        print("\nNOTE: USD pose is FROZEN but PhysX sees the car move.\n"
              "Use --pose-source physx with run_purepursuit.py.")
        pose_flag = "--pose-source physx"
    else:
        print("\nNOTE: USD pose could not be read; PhysX pose works.")
        pose_flag = "--pose-source physx"

    # ---- 3: steering sign ----------------------------------------------------
    # Both controllers assume +steer turns the car left (CCW yaw).
    print(f"\nheading turned {math.degrees(total_turn):.0f} deg in total; "
          f"steer/yaw-rate correlation {sign_corr:+.4f} (positive = left)")
    if total_turn < math.radians(5.0):
        print("\nFAIL: the car moved but its heading barely changed.\n"
              "Steering is not reaching the wheels.")
        return 1
    if sign_corr < 0.0:
        print("\nFAIL: steer sign is flipped (+steer turned the car right).\n"
              f"Rerun with --steer-sign {-args.steer_sign:g}, and pass the same "
              "flag to run_purepursuit.py.")
        return 1

    print("\nOK: moved, steered, and +steer turns left.")
    print("Flags for run_purepursuit.py on this stage:")
    print(f"  {pose_flag}")
    print(f"  --steer-sign {args.steer_sign:g}")
    if args.enable_gravity:
        print("  --enable-gravity")
    return 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    finally:
        sim_app.close()
    sys.exit(code)
