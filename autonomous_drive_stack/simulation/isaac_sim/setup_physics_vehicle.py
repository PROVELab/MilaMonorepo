"""Prepare Prove_sim_physics.usda for the real Mila PhysX vehicle.

Run this inside Isaac Sim's Script Editor *after* opening
``Prove_sim_physics.usda``.  It is intentionally a bridge, not a replacement
for the known-good sensor scene:

* /Mila/Mila_Root is the controller-enabled PhysX vehicle.
* /Root/Car remains as the legacy camera/LiDAR sensor rig.
* the legacy rig is made non-physical and follows the PhysX chassis every
  update, so its existing render products and topic wiring keep working.

The script exports ``Prove_sim_physics_ready.usda``.  Re-run this helper each
time that exported stage is opened: the per-frame follow subscription is an
Isaac runtime object and cannot be serialized into USD.
"""

from __future__ import annotations

import builtins
import os
from pathlib import Path

import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdPhysics


PHYSX_VEHICLE_PATH = "/Mila/Mila_Root"
LEGACY_SENSOR_RIG_PATH = "/Root/Car"
REQUIRED_CONTROLLER_ATTRIBUTES = (
    "physxVehicleController:steer",
    "physxVehicleController:accelerator",
    "physxVehicleController:brake0",
)


def hold_vehicle(vehicle: Usd.Prim) -> None:
    """Start in a safe stationary state until the live controller is added."""
    commands = {
        "physxVehicleController:steer": 0.0,
        "physxVehicleController:accelerator": 0.0,
        "physxVehicleController:brake0": 1.0,
        "physxVehicleController:brake1": 1.0,
    }
    for name, value in commands.items():
        attribute = vehicle.GetAttribute(name)
        if attribute.IsValid():
            attribute.Set(value)


def fail(message: str) -> None:
    raise RuntimeError(f"Physics vehicle setup: {message}")


def world_transform(prim: Usd.Prim) -> Gf.Matrix4d:
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def set_world_transform(prim: Usd.Prim, desired_world: Gf.Matrix4d) -> None:
    """Author a local matrix that gives ``prim`` the requested world pose."""
    parent = prim.GetParent()
    parent_world = (
        world_transform(parent) if parent and parent.IsValid() else Gf.Matrix4d(1.0)
    )
    local = desired_world * parent_world.GetInverse()
    xformable = UsdGeom.Xformable(prim)
    # The legacy car is only a sensor carrier in this stage variant.  A single
    # matrix op avoids assumptions about its source xform-op order.
    xformable.MakeMatrixXform().Set(local)


def disable_legacy_physics(legacy_rig: Usd.Prim) -> tuple[int, int]:
    """Prevent the overlapping legacy visual car from affecting the vehicle."""
    disabled_bodies = 0
    disabled_collisions = 0
    for prim in Usd.PrimRange(legacy_rig):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(False)
            disabled_bodies += 1
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
            disabled_collisions += 1
    return disabled_bodies, disabled_collisions


def main() -> None:
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        fail("no stage is open")

    vehicle = stage.GetPrimAtPath(PHYSX_VEHICLE_PATH)
    legacy_rig = stage.GetPrimAtPath(LEGACY_SENSOR_RIG_PATH)
    if not vehicle.IsValid():
        fail(f"PhysX vehicle {PHYSX_VEHICLE_PATH} was not found")
    if not legacy_rig.IsValid():
        fail(f"legacy sensor rig {LEGACY_SENSOR_RIG_PATH} was not found")

    missing = [
        name for name in REQUIRED_CONTROLLER_ATTRIBUTES
        if not vehicle.GetAttribute(name).IsValid()
    ]
    if missing:
        fail(
            f"{PHYSX_VEHICLE_PATH} is not a PhysX vehicle; missing {missing}. "
            "Check that mila_vehicle.usd was checked out through Git LFS."
        )

    # Start the physical chassis exactly where the current rendered sensor rig
    # is parked.  Thereafter the rig follows the chassis, not vice versa.
    set_world_transform(vehicle, world_transform(legacy_rig))
    hold_vehicle(vehicle)
    bodies, collisions = disable_legacy_physics(legacy_rig)

    def sync_sensor_rig(_event) -> None:
        # Updating while paused is useful after a Reset; while playing this is
        # a one-frame bridge from the PhysX chassis to the old sensor mounts.
        current_stage = omni.usd.get_context().get_stage()
        current_vehicle = current_stage.GetPrimAtPath(PHYSX_VEHICLE_PATH)
        current_rig = current_stage.GetPrimAtPath(LEGACY_SENSOR_RIG_PATH)
        if current_vehicle.IsValid() and current_rig.IsValid():
            # Keep the imported asset safely parked until the path-to-PhysX
            # controller deliberately takes ownership of these attributes.
            hold_vehicle(current_vehicle)
            set_world_transform(current_rig, world_transform(current_vehicle))

    old_subscription = getattr(builtins, "prove_physics_sensor_rig_subscription", None)
    if old_subscription is not None:
        try:
            old_subscription.unsubscribe()
        except AttributeError:
            pass
    subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
        sync_sensor_rig, name="PROVE physical vehicle sensor-rig follower"
    )
    builtins.prove_physics_sensor_rig_subscription = subscription

    root_layer = stage.GetRootLayer()
    if not root_layer.realPath:
        fail("open the saved Prove_sim_physics.usda file before running this helper")
    output_path = Path(root_layer.realPath).with_name("Prove_sim_physics_ready.usda")
    if not root_layer.Export(os.fspath(output_path)):
        fail(f"could not export {output_path}")

    print("Physics vehicle is ready.")
    print(f"  PhysX chassis: {PHYSX_VEHICLE_PATH}")
    print(f"  Sensor rig:    {LEGACY_SENSOR_RIG_PATH} (following chassis)")
    print(f"  Disabled:      {bodies} legacy rigid body/bodies, {collisions} collision shape(s)")
    print(f"  Saved stage:   {output_path}")
    print("The chassis is held on both brakes until a controller takes ownership.")
    print("Press Play, then run setup_localization_publishers.py to attach truth/IMU to the PhysX chassis.")


main()
