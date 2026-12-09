"""
on_play.py — Mila lateral control, written for the IsaacSimTemplate BootCode hooks.

Drop this (and on_stop.py) into autonomous_drive_stack/IsaacSim/BootCode/.
boot.py loads it on Play, calls run(runtime) once, then step(runtime) every app
update, then on_stop.run(runtime) when you hit Stop.

WHY THIS FILE EXISTS
--------------------
The controller lives in autonomous_drive_stack/control/mila_control/, which has
no Isaac imports and is verified against closed-form answers on a laptop. This
file is only the adapter between that and Isaac:

    read pose -> controller.step() -> write physxVehicleController:steer

Mila is a PhysX Vehicle, not a jointed articulation. There are no joints to
write to; the interface is three normalised floats on the vehicle prim. The
asset declares physxVehicleAckermannSteering, so the inner/outer wheel split
happens inside the engine and we do not compute it here.

UNVERIFIED: I have not been able to run Isaac Sim. Calls marked [USD] are read
straight out of mila_vehicle.usd and are certain; calls marked [ASSUMED] are
Isaac/Omniverse APIs I believe are right but have not executed. If something
fails, it is almost certainly an [ASSUMED] line.
"""

import copy
import math
import os
import sys

import carb.settings
import omni.timeline
import omni.usd
from omni.kit.viewport.utility import get_active_viewport
from pxr import Usd, UsdGeom

# ---------------------------------------------------------------- settings --

# [USD] Verified in mila_vehicle.usd: the prim carrying physxVehicleController.
# Map.usda also has a /FancyCar with its own vehicle controller — that is a
# different, heavier vehicle (2708 kg vs Mila's 907) and is not what we drive.
VEHICLE_PRIM = "/Mila/Mila_Root"

# [USD] physxVehicleAckermannSteering:maxSteerAngle = 0.5 rad. The steer input
# is normalised to [-1, 1], so a command in radians is divided by this.
MAX_STEER_ANGLE = 0.5

CAMERA_PATH = "/FancyCar/ThirdPersonFollowCam"
CAMERA_BINDINGS_SETTING = "/exts/omni.kit.viewport.window/bindings/camera"

PATH_NAME = "circle"        # straight | circle | slalom | figure_eight
CONTROLLER = "pure_pursuit"  # pure_pursuit | mpc
TARGET_SPEED = 5.0           # m/s
KP_THROTTLE = 0.15           # throttle per m/s of speed error

# If the car steers the opposite way to the path, flip this to -1.0. Fix it
# here, not in the controller: the controller's sign convention is verified
# against analytic answers and is not the thing that is wrong.
STEER_SIGN = 1.0

LOG_CSV = "/tmp/mila_control_run.csv"


def _find_control_package():
    """Locate autonomous_drive_stack/control so mila_control can be imported.

    This file lives in autonomous_drive_stack/IsaacSim/BootCode/, so the
    package is two directories up and across. Walk up from both this file and
    the open stage, because the Script Editor's __file__ is unreliable.
    """
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [os.path.normpath(os.path.join(here, "..", "..", "control"))]

    stage = omni.usd.get_context().get_stage()
    root_layer = stage.GetRootLayer() if stage else None
    stage_file = root_layer.realPath if root_layer else ""
    if stage_file:
        folder = os.path.dirname(os.path.abspath(stage_file))
        for _ in range(5):
            candidates.append(os.path.join(folder, "control"))
            folder = os.path.dirname(folder)

    for c in candidates:
        if os.path.isfile(os.path.join(c, "mila_control", "__init__.py")):
            return c
    raise ImportError(
        "Could not find autonomous_drive_stack/control. Checked:\n  "
        + "\n  ".join(candidates))


def _quat_to_yaw(q):
    """Yaw about Z. The stage is Z-up (verified: upAxis = "Z" in Map.usda)."""
    w = q.GetReal()
    i, j, k = q.GetImaginary()
    return math.atan2(2.0 * (w * k + i * j), 1.0 - 2.0 * (j * j + k * k))


def _pose(stage, prim_path=VEHICLE_PRIM):
    """[ASSUMED] World (x, y, yaw) of the vehicle, read from the USD xform,
    which PhysX writes back each step."""
    prim = stage.GetPrimAtPath(prim_path)
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    return float(t[0]), float(t[1]), _quat_to_yaw(m.ExtractRotationQuat())


def _drive(prim, steer_rad, accelerator=0.0, brake=0.0):
    """[USD] Write one command. steer is normalised against maxSteerAngle."""
    s = max(-1.0, min(1.0, STEER_SIGN * steer_rad / MAX_STEER_ANGLE))
    prim.GetAttribute("physxVehicleController:steer").Set(float(s))
    prim.GetAttribute("physxVehicleController:accelerator").Set(
        float(max(0.0, min(1.0, accelerator))))
    prim.GetAttribute("physxVehicleController:brake0").Set(
        float(max(0.0, min(1.0, brake))))


# -------------------------------------------------------------------- run ---

def run(runtime):
    """Called once on Play."""
    stage = omni.usd.get_context().get_stage()

    # --- vehicle ---------------------------------------------------------
    prim = stage.GetPrimAtPath(VEHICLE_PRIM)
    if not prim or not prim.IsValid():
        print(f"[mila] ERROR: no prim at {VEHICLE_PRIM}")
        print("[mila] top-level prims on this stage:")
        for p in stage.Traverse():
            if str(p.GetPath()).count("/") <= 1:
                print(f"[mila]     {p.GetPath()}  [{p.GetTypeName()}]")
        return

    if not prim.GetAttribute("physxVehicleController:steer").IsValid():
        print(f"[mila] ERROR: {VEHICLE_PRIM} has no physxVehicleController:steer")
        print("[mila] it is not a PhysX vehicle, or the stage is the wrong one")
        return
    runtime["prim"] = prim

    # --- controller ------------------------------------------------------
    try:
        control_dir = _find_control_package()
    except ImportError as e:
        print(f"[mila] {e}")
        return
    if control_dir not in sys.path:
        sys.path.insert(0, control_dir)

    from mila_control import path as P
    from mila_control.vehicle import VehicleParams

    vp = VehicleParams()
    paths = {
        "straight": lambda: P.straight(100.0),
        "circle": lambda: P.circle(radius=15.0, turns=1.5),
        "slalom": lambda: P.slalom(160.0, 4.0, 40.0),
        "figure_eight": lambda: P.figure_eight(radius=30.0),
    }
    ref = paths[PATH_NAME]()

    # Feasibility BEFORE driving. Mila's R_min is 5.09 m; a path tighter than
    # that is untrackable by any controller and the divergence would not be a
    # controller bug. Ten seconds of arithmetic beats an afternoon of tuning.
    ok, msg = ref.check_feasible(vp.wheel_base, vp.max_steer)
    print(f"[mila] path '{PATH_NAME}': {ref.length:.1f} m, {msg}")
    if not ok:
        print("[mila] REFUSING TO DRIVE: path is not physically trackable.")
        return

    if CONTROLLER == "mpc":
        try:
            from mila_control.mpc import MPC, MPCConfig
            ctl = MPC(ref, MPCConfig(wheel_base=vp.wheel_base,
                                     cg_to_rear_axle=vp.cg_to_rear_axle,
                                     max_steer=vp.max_steer))
        except ImportError as e:
            print(f"[mila] MPC unavailable ({e}); falling back to Pure Pursuit")
            from mila_control.pure_pursuit import PurePursuit, PurePursuitConfig
            ctl = PurePursuit(ref, PurePursuitConfig(
                wheel_base=vp.wheel_base, cg_to_rear_axle=vp.cg_to_rear_axle,
                max_steer=vp.max_steer))
    else:
        from mila_control.pure_pursuit import PurePursuit, PurePursuitConfig
        ctl = PurePursuit(ref, PurePursuitConfig(
            wheel_base=vp.wheel_base, cg_to_rear_axle=vp.cg_to_rear_axle,
            max_steer=vp.max_steer))

    runtime["ctl"] = ctl
    runtime["ref"] = ref
    runtime["rows"] = []
    runtime["prev_xy"] = None
    runtime["last_t"] = omni.timeline.get_timeline_interface().get_current_time()
    runtime["n"] = 0

    # --- camera (same behaviour as the stock template) -------------------
    viewport = get_active_viewport()
    if viewport is not None and stage.GetPrimAtPath(CAMERA_PATH).IsValid():
        settings = carb.settings.get_settings()
        runtime["camera_bindings"] = copy.deepcopy(
            settings.get(CAMERA_BINDINGS_SETTING))
        settings.set(CAMERA_BINDINGS_SETTING, {})
        viewport.camera_path = CAMERA_PATH
        runtime["viewport"] = viewport

    print(f"[mila] {CONTROLLER} on '{PATH_NAME}', target {TARGET_SPEED} m/s. "
          f"Driving {VEHICLE_PRIM}.")


# ------------------------------------------------------------------- step ---

def step(runtime):
    """Called every app update while playing."""
    ctl = runtime.get("ctl")
    prim = runtime.get("prim")
    if ctl is None or prim is None:
        return

    # step() fires on the APP update stream, not the physics step, so derive dt
    # from stage time. A non-positive dt means paused or a repeated frame.
    now = omni.timeline.get_timeline_interface().get_current_time()
    dt = now - runtime["last_t"]
    if dt <= 1e-6:
        return
    runtime["last_t"] = now

    stage = omni.usd.get_context().get_stage()
    x, y, yaw = _pose(stage)

    # Finite-difference the speed from position rather than trusting a wheel
    # rate: wheel speed times radius overstates ground speed whenever a wheel
    # slips, and MPC's A and B matrices both scale with v.
    prev = runtime.get("prev_xy")
    speed = math.hypot(x - prev[0], y - prev[1]) / dt if prev else 0.0
    runtime["prev_xy"] = (x, y)

    # The pose above is the rigid body's, i.e. the centre of mass. Both
    # controllers' geometry is derived about the REAR AXLE, which on Mila is
    # 1.251 m back — not wheel_base/2.
    cx, cy = ctl.rear_axle(x, y, yaw, from_cg=True)
    steer, dbg = ctl.step(cx, cy, yaw, speed, dt)

    finished = getattr(ctl, "finished", False) or getattr(
        getattr(ctl, "state", None), "finished", False)
    if finished:
        _drive(prim, 0.0, accelerator=0.0, brake=1.0)
        if not runtime.get("announced_end"):
            runtime["announced_end"] = True
            print(f"[mila] reached the end of the path at t={now:.1f} s")
        return

    err = TARGET_SPEED - speed
    throttle = max(0.0, min(1.0, KP_THROTTLE * err))
    brake = max(0.0, min(1.0, -KP_THROTTLE * err)) if err < -0.5 else 0.0
    _drive(prim, steer, accelerator=throttle, brake=brake)

    runtime["rows"].append((now, x, y, yaw, speed, steer, dbg.cross_track))
    runtime["n"] += 1
    if runtime["n"] % 60 == 0:
        print(f"[mila] t={now:6.2f}  steer={math.degrees(steer):+6.2f}d  "
              f"xte={dbg.cross_track:+6.3f}  v={speed:5.2f}")
