"""
Shared Isaac Sim setup for the Mila simulation scripts.

Targets Isaac Sim 6.1 (what the team is running — the title bar says
"Isaac Sim Python 6.1.0"). The `isaacsim.*` namespace replaced `omni.isaac.*`
at 4.5; anything you find online on the old namespace will not import.

IMPORT ORDER MATTERS. Everything here comes from extensions that only exist once
`SimulationApp` has booted the Kit runtime, which is why this module has no
top-level isaacsim imports and does them inside functions instead. The entry
points construct SimulationApp first, then import this.

--------------------------------------------------------------------------
WHAT CHANGED, AND WHY THE FIRST VERSION LOADED THE BUICK AND CRASHED
--------------------------------------------------------------------------
Two bugs, both mine, both now fixed:

1.  IT POINTED AT THE WRONG STAGE. The old MILA_STAGE constant pointed at
    `autonomous_drive_stack/simulation/FirstMilaStage_light.usda`, because when
    I wrote it that was the only stage in the monorepo. That stage loads the
    Buick as a *visual payload* with no physics at all. The drivable Mila lives
    in a different repo entirely — PROVELab/autonomous-drive-stack, at
    `simulation/parking_lot/parking_lot.usda`, which sublayers
    `mila_vehicle.usd`. If you only have the monorepo checked out, the Buick
    stage is the only thing there is, so that is what it loaded.

2.  IT DROVE THE WRONG INTERFACE. The old code built an `AckermannController`
    and wrote joint position/velocity targets. Mila is a **PhysX Vehicle** —
    suspension raycasts and wheel attachments, NOT a jointed articulation.
    There are no joints to write to. Wrapping it in `Articulation` and asking
    for `dof_names` is what produced the crash: the code then indexes into
    something that does not exist.

    PhysX Vehicle instead takes three normalised floats on the vehicle prim:

        physxVehicleController:steer         [-1, 1], scaled by maxSteerAngle
        physxVehicleController:accelerator   [0, 1]
        physxVehicleController:brake0        [0, 1]

    The asset already declares `physxVehicleAckermannSteering`, so the
    inner/outer wheel split happens inside the engine. The whole Ackermann code
    path is deleted.

--------------------------------------------------------------------------
UNVERIFIED — I cannot run Isaac Sim, so this has not been executed.
Every Isaac API call below is marked [VERIFIED] where it is read straight out
of the USD we have in hand, or [ASSUMED] where it is an Isaac API I believe is
right but have not run. Start with --list-vehicle, which only reads the stage.
--------------------------------------------------------------------------
"""

from __future__ import annotations

import os
from typing import List, Optional, Tuple

# [VERIFIED] Prim paths read directly out of mila_vehicle.usd.
VEHICLE_PRIM = "/Mila/Mila_Root"
VEHICLE_ROOT = "/Mila"

# [VERIFIED] from the USD: maxSteerAngle = 0.5 rad. The steer input is
# normalised, so a command in radians is divided by this.
MAX_STEER_ANGLE = 0.5

# get_pose() returns the Mila_Root prim ORIGIN, not the centre of mass: the CoM
# is a separate physics:centerOfMass offset (x = -0.139) that never appears in
# the xform. In that body frame the rear axle is at x = -1.39, so the offset
# from what we read to the rear axle is 1.39 m. (cg_to_rear_axle = 1.251 is
# correct FROM THE COM, but nothing here hands us the CoM.)
ORIGIN_TO_REAR_AXLE = 1.39

# The lidar whose cloud feeds /point_cloud (and so fusion and the live
# planner's "Ouster" frame) on Map_manual / isaacsim-compilation stages.
LIDAR_PRIM = ("/Mila/Mila_Root/SensorStudy/tn__SensorPlacementModel_wKG/"
              "tn__700108702Rev80OSExteriorSpecOS1BH_04302026A_ui0FIRZ0pJAY0i0l0d1/lidar/sensor")


def relative_pose_2d(child: str, parent: str = VEHICLE_PRIM):
    """(x, y, yaw) of prim `child` in the frame of prim `parent`, projected to
    the ground plane. Scale is removed, so unit-resolve scales on sensor
    models do not leak into the result."""
    import math
    import omni.usd
    from pxr import Gf, Usd, UsdGeom

    stage = omni.usd.get_context().get_stage()
    def world(path):
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"prim not found: {path}")
        m = Gf.Matrix4d(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
        m.Orthonormalize()
        return m
    rel = world(child) * world(parent).GetInverse()     # child in parent (row-vector convention)
    t = rel.ExtractTranslation()
    ax = rel.TransformDir(Gf.Vec3d(1, 0, 0))
    return float(t[0]), float(t[1]), math.atan2(ax[1], ax[0])

# Where the drivable Mila stage might be. The monorepo does NOT contain it
# today — it is in the separate autonomous-drive-stack repo — so we search
# several plausible layouts rather than hardcoding one and failing obscurely.
_HERE = os.path.dirname(os.path.abspath(__file__))
_CONTROL = os.path.dirname(_HERE)
_ADS = os.path.dirname(_CONTROL)                 # autonomous_drive_stack/
_REPO = os.path.dirname(_ADS)                    # MilaMonorepo/

STAGE_SEARCH_PATHS = [
    # isaacsim-compilation: same mila_vehicle.usd (same sha), in isaac_stage/
    os.path.join(_ADS, "simulation", "isaac_stage", "parking_lot.usda"),
    # If the parking lot stage ever moves into the monorepo:
    os.path.join(_ADS, "simulation", "parking_lot", "parking_lot.usda"),
    # Sibling checkout of autonomous-drive-stack next to the monorepo:
    os.path.join(_REPO, "..", "autonomous-drive-stack", "simulation",
                 "parking_lot", "parking_lot.usda"),
    os.path.join(os.path.expanduser("~"), "Projects", "autonomous-drive-stack",
                 "simulation", "parking_lot", "parking_lot.usda"),
]

# The Buick stage. Kept ONLY so the error message can tell you that you have
# found this one instead of the one you want. It is not drivable.
BUICK_STAGE = os.path.join(_ADS, "simulation", "FirstMilaStage_light.usda")


def find_stage(explicit: Optional[str] = None) -> str:
    """Locate the drivable Mila stage, or explain exactly what to do.

    An explicit --stage path always wins. Otherwise we search the known
    layouts. If we only find the Buick stage, say so loudly rather than loading
    it and letting the user wonder why there is a 1960s coupe on screen.
    """
    if explicit:
        if not os.path.exists(explicit):
            raise FileNotFoundError(f"--stage given but not found: {explicit}")
        # Absolute, so the stage's relative references (./ParkingGarageAssets/...)
        # resolve against the stage's folder, not Isaac's working directory.
        return os.path.abspath(explicit)

    for p in STAGE_SEARCH_PATHS:
        if os.path.exists(p):
            return os.path.abspath(p)

    msg = [
        "",
        "Could not find the drivable Mila stage (parking_lot.usda).",
        "",
        "It is NOT in MilaMonorepo. It lives in a separate repository:",
        "",
        "    git clone https://github.com/PROVELab/autonomous-drive-stack.git",
        "    cd autonomous-drive-stack && git lfs install && git lfs pull",
        "",
        "then point this script at it:",
        "",
        "    --stage /path/to/autonomous-drive-stack/simulation/parking_lot/parking_lot.usda",
        "",
        "Searched:",
    ]
    msg += [f"    {os.path.normpath(p)}" for p in STAGE_SEARCH_PATHS]
    if os.path.exists(BUICK_STAGE):
        msg += [
            "",
            "NOTE: FirstMilaStage_light.usda IS present in this repo, but that",
            "stage loads the Buick as a visual payload with no physics — no",
            "articulation, no PhysX vehicle, nothing to steer. Loading it is",
            "what the previous version of this script did by mistake.",
        ]
    raise FileNotFoundError("\n".join(msg))


def check_lfs(path: str) -> Tuple[bool, str]:
    """Is this a real USD, or an un-pulled Git LFS pointer?

    Both repos track *.usd through LFS. A clone without `git lfs pull` leaves
    ~130-byte text pointers in place of the assets, and Isaac's failure mode is
    an obscure USD parse error that never mentions LFS.
    """
    if not os.path.exists(path):
        return False, f"missing: {path}"
    size = os.path.getsize(path)
    if size < 1024:
        with open(path, "rb") as fh:
            if b"git-lfs" in fh.read(200):
                return False, (f"{os.path.basename(path)} is an un-pulled Git LFS "
                               f"pointer ({size} B). Run: git lfs install && git lfs pull")
    return True, f"{os.path.basename(path)} ({size/1e6:.1f} MB)"


def open_stage(stage_path: str, physics_dt: float):
    """Open the team's stage and wrap it in a World. [ASSUMED]

    We OPEN the existing stage rather than building a new one and referencing
    the vehicle into it: the parking lot already carries the PhysicsScene,
    collision geometry, cones and the Ouster sensor rig, and rebuilding that
    by hand would drift from what the team actually uses.
    """
    from isaacsim.core.api import World
    from isaacsim.core.utils.stage import open_stage as _open

    _open(stage_path)
    world = World(stage_units_in_meters=1.0,
                  physics_dt=physics_dt, rendering_dt=physics_dt)
    return world


def get_vehicle(prim_path: str = VEHICLE_PRIM, list_only: bool = False):
    """Return the vehicle prim, verifying it is actually a PhysX vehicle.

    Checks for the controller attributes rather than assuming — a wrong prim
    path otherwise fails silently later, with the car simply never moving.
    """
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)

    if not prim or not prim.IsValid():
        print(f"\nERROR: no prim at {prim_path}")
        print("Prims on this stage (top two levels):")
        for p in stage.Traverse():
            if str(p.GetPath()).count("/") <= 2:
                print(f"    {p.GetPath()}  [{p.GetTypeName()}]")
        return None

    needed = ["physxVehicleController:steer",
              "physxVehicleController:accelerator",
              "physxVehicleController:brake0"]
    missing = [a for a in needed if not prim.GetAttribute(a).IsValid()]

    if list_only or missing:
        print(f"\nprim: {prim.GetPath()}  [{prim.GetTypeName()}]")
        print(f"applied schemas: {list(prim.GetAppliedSchemas())}")
        phys = sorted(a.GetName() for a in prim.GetAttributes()
                      if a.GetName().startswith("physx"))
        print(f"{len(phys)} physx attributes:")
        for a in phys[:30]:
            print(f"    {a}")
        if missing:
            print(f"\nERROR: missing vehicle controller attributes: {missing}")
            print("This prim is not a PhysX vehicle. Is the stage the right one?")
            return None
        return None if list_only else prim

    return prim


def drive(prim, steer_rad: float, accelerator: float = 0.0,
          brake: float = 0.0, steer_sign: float = 1.0) -> float:
    """Write one control command to the PhysX vehicle. [ASSUMED]

    `steer_rad` is a steering angle in radians, the same quantity both
    controllers produce. PhysX wants it normalised against maxSteerAngle, so
    this does that conversion in one place.

    steer_sign: I have NOT verified whether positive steer turns left or right
    in this asset. If the car tracks mirror-image, flip this to -1 rather than
    negating the controller, which would be the wrong place to fix it.
    """
    s = float(max(-1.0, min(1.0, steer_sign * steer_rad / MAX_STEER_ANGLE)))
    prim.GetAttribute("physxVehicleController:steer").Set(s)
    prim.GetAttribute("physxVehicleController:accelerator").Set(
        float(max(0.0, min(1.0, accelerator))))
    prim.GetAttribute("physxVehicleController:brake0").Set(
        float(max(0.0, min(1.0, brake))))
    hb = prim.GetAttribute("physxVehicleController:brake1")
    if hb.IsValid():
        hb.Set(0.0)                    # handbrake off; don't rely on the stage
    return s


def set_gravity(enabled: bool, prim_path: str = VEHICLE_PRIM) -> None:
    """Override physxRigidBody:disableGravity on the vehicle for this run.

    Map_manual.usda and Map.usda ship with gravity DISABLED on Mila_Root.
    A PhysX vehicle gets tyre grip from load on the suspension, so with no
    gravity the tyres have little or none. This changes the open stage in
    memory only; the .usda on disk is untouched. Call before world.reset().
    """
    import omni.usd
    prim = omni.usd.get_context().get_stage().GetPrimAtPath(prim_path)
    attr = prim.GetAttribute("physxRigidBody:disableGravity") if prim else None
    if attr is None or not attr.IsValid():
        print(f"gravity: {prim_path} has no disableGravity attribute; unchanged")
        return
    before = bool(attr.Get())
    attr.Set(not enabled)
    print(f"gravity on {prim_path}: {'off' if before else 'on'} in the stage, "
          f"forced {'on' if enabled else 'off'} for this run")


def get_pose(prim_path: str = VEHICLE_PRIM, source: str = "usd"):
    """World pose of the vehicle prim origin as (x, y, yaw). [ASSUMED]

    source="usd" reads the USD xform. That only moves if PhysX writes poses
    back to USD, which recent Isaac versions may not do when Fabric is on: the
    symptom is x/y frozen at the spawn point while the car visibly drives.

    source="physx" asks PhysX for the rigid body transform directly, which
    does not depend on USD write-back. run_openloop.py prints both so you can
    see which one actually updates on your machine.
    """
    import math

    if source == "physx":
        from omni.physx import get_physx_interface
        tf = get_physx_interface().get_rigidbody_transformation(prim_path)
        if not tf or not tf.get("ret_val", False):
            raise RuntimeError(f"PhysX has no rigid body at {prim_path}")
        p, r = tf["position"], tf["rotation"]      # rotation is (x, y, z, w)
        i, j, k, w = float(r[0]), float(r[1]), float(r[2]), float(r[3])
        yaw = math.atan2(2.0 * (w * k + i * j), 1.0 - 2.0 * (j * j + k * k))
        return float(p[0]), float(p[1]), float(yaw)

    import omni.usd
    from pxr import Usd, UsdGeom

    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(prim_path)
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    q = m.ExtractRotationQuat()
    w = q.GetReal()
    i, j, k = q.GetImaginary()
    yaw = math.atan2(2.0 * (w * k + i * j), 1.0 - 2.0 * (j * j + k * k))
    return float(t[0]), float(t[1]), float(yaw)


# --- Localization IMU -------------------------------------------------------
# Same sensor and graph as simulation/isaac_sim/setup_localization_publishers.py,
# made at runtime. In Isaac 6 an IMU prim saved in the stage file never
# registers with the sensor backend (the topic exists but stays silent), so it
# has to be created through the experimental physics API in the running
# process, every run, after the stage opens and before Play.
IMU_GRAPH = "/LocalizationImuGraph"
_imu_runtime = None   # keep the Python wrapper alive, or the sensor stops


def add_imu_publisher(body_path: str = VEHICLE_PRIM, topic: str = "/imu") -> str:
    """Attach an IMU to the car body and publish it as sensor_msgs/Imu.

    The IMU sits at the body origin with the body's axes, so its orientation
    is the Mila_Root orientation in world, which magnetometer_simulator.py
    turns into a magnetic field. Stamps are sim time, like /ground_truth/pose.
    """
    global _imu_runtime
    import numpy as np
    import omni.graph.core as og
    import omni.usd
    from isaacsim.sensors.experimental.physics import IMU, IMUSensor
    from pxr import Sdf

    stage = omni.usd.get_context().get_stage()
    sensor_path = f"{body_path}/localization_imu"
    for path in (sensor_path, IMU_GRAPH):
        if stage.GetPrimAtPath(path).IsValid():
            stage.RemovePrim(path)

    _imu_runtime = IMUSensor(IMU.create(
        sensor_path,
        translations=np.array([[0.0, 0.0, 0.0]]),
        orientations=np.array([[1.0, 0.0, 0.0, 0.0]]),
        linear_acceleration_filter_size=1,
        angular_velocity_filter_size=1,
        orientation_filter_size=1,
    ))

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": IMU_GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Playback", "omni.graph.action.OnPlaybackTick"),
                ("Gate", "isaacsim.core.nodes.IsaacSimulationGate"),
                ("ReadImu", "isaacsim.sensors.physics.IsaacReadIMU"),
                ("SimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Publisher", "isaacsim.ros2.bridge.ROS2PublishImu"),
            ],
            keys.CONNECT: [
                ("Playback.outputs:tick", "Gate.inputs:execIn"),
                ("Gate.outputs:execOut", "ReadImu.inputs:execIn"),
                ("ReadImu.outputs:execOut", "Publisher.inputs:execIn"),
                ("ReadImu.outputs:linAcc", "Publisher.inputs:linearAcceleration"),
                ("ReadImu.outputs:angVel", "Publisher.inputs:angularVelocity"),
                ("ReadImu.outputs:orientation", "Publisher.inputs:orientation"),
                ("SimulationTime.outputs:simulationTime", "Publisher.inputs:timeStamp"),
                ("Context.outputs:context", "Publisher.inputs:context"),
            ],
            keys.SET_VALUES: [
                ("Context.inputs:useDomainIDEnvVar", True),
                ("Gate.inputs:step", 1),
                ("ReadImu.inputs:readGravity", True),
                ("ReadImu.inputs:useLatestData", True),
                ("Publisher.inputs:frameId", "imu_link"),
                ("Publisher.inputs:topicName", topic),
                ("Publisher.inputs:queueSize", 10),
                ("Publisher.inputs:publishAngularVelocity", True),
                ("Publisher.inputs:publishLinearAcceleration", True),
                ("Publisher.inputs:publishOrientation", True),
            ],
        },
    )
    stage.GetPrimAtPath(f"{IMU_GRAPH}/ReadImu").GetRelationship(
        "inputs:imuPrim").SetTargets([Sdf.Path(sensor_path)])
    return sensor_path
