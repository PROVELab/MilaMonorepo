"""Finish configuring Prove_sim_physx.usda inside Isaac Sim.

The USD composition layer mounts the existing camera and Ouster sensor trees
under /Mila/Mila_Root.  This helper redirects every existing USD relationship
that targets the retired /Root/Car subtree to the equivalent live path under
the physical chassis, then saves Prove_sim_physx_ready.usda.

Run once in Isaac's Script Editor after opening Prove_sim_physx.usda.  It does
not modify Prove_sim.usd.
"""

from __future__ import annotations

import os
from pathlib import Path

import omni.usd
from pxr import Sdf, Usd


LEGACY_ROOT = Sdf.Path("/Root/Car")
PHYSX_ROOT = Sdf.Path("/Mila/Mila_Root")
REQUIRED_SENSOR_PATHS = (
    "/Mila/Mila_Root/cameras/Left",
    "/Mila/Mila_Root/cameras/Right",
    "/Mila/Mila_Root/cameras/Front",
    "/Mila/Mila_Root/lidar/sensor",
)


def fail(message: str) -> None:
    raise RuntimeError(f"PhysX sensor migration: {message}")


def remap(path: Sdf.Path) -> Sdf.Path:
    suffix = str(path)[len(str(LEGACY_ROOT)):]
    return Sdf.Path(f"{PHYSX_ROOT}{suffix}")


def main() -> None:
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        fail("no stage is open")

    vehicle = stage.GetPrimAtPath(PHYSX_ROOT)
    if not vehicle.IsValid():
        fail(f"physical chassis {PHYSX_ROOT} was not found")
    for path in REQUIRED_SENSOR_PATHS:
        if not stage.GetPrimAtPath(path).IsValid():
            fail(f"expected mounted sensor {path} was not found")

    # Persist a safe initial command in the exported layer.  The later live
    # path controller will own these same attributes; this merely prevents an
    # imported asset default from moving the car before that controller starts.
    for name, value in {
        "physxVehicleController:steer": 0.0,
        "physxVehicleController:accelerator": 0.0,
        "physxVehicleController:brake0": 1.0,
        "physxVehicleController:brake1": 1.0,
    }.items():
        attribute = vehicle.GetAttribute(name)
        if attribute.IsValid():
            attribute.Set(value)

    rewritten = []
    for prim in Usd.PrimRange(stage.GetPseudoRoot()):
        for relationship in prim.GetRelationships():
            targets = relationship.GetTargets()
            replacements = [remap(target) if target.HasPrefix(LEGACY_ROOT) else target for target in targets]
            if replacements != targets:
                relationship.SetTargets(replacements)
                rewritten.append((str(relationship.GetPath()), targets, replacements))

    if not rewritten:
        print("No /Root/Car relationship targets needed migration.")
    else:
        print(f"Redirected {len(rewritten)} relationship(s) to {PHYSX_ROOT}:")
        for relationship_path, old_targets, new_targets in rewritten:
            print(f"  {relationship_path}: {list(old_targets)} -> {list(new_targets)}")

    root_layer = stage.GetRootLayer()
    if not root_layer.realPath:
        fail("open saved Prove_sim_physx.usda from disk before running this helper")
    output_path = Path(root_layer.realPath).with_name("Prove_sim_physx_ready.usda")
    if not root_layer.Export(os.fspath(output_path)):
        fail(f"could not export {output_path}")

    print("PhysX sensor migration is ready.")
    print(f"  chassis: {PHYSX_ROOT}")
    print(f"  saved:   {output_path}")
    print("Next: run setup_localization_publishers.py, then use the saved localization stage.")


main()
