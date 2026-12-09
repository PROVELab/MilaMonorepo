"""Inspect a loaded Isaac Sim stage (pxr only; no ROS or NumPy required).

From Isaac Sim's Script Editor, with this directory on sys.path:
    import json, omni.usd
    from inspect_isaac_frames import inspect_stage
    print(json.dumps(inspect_stage(omni.usd.get_context().get_stage()), indent=2))

Or: python inspect_isaac_frames.py /path/to/Prove_sim.usd
The offline stage must have its referenced sensor assets available.
"""
import json
import math

from pxr import Gf, Usd, UsdGeom


def rigid_pose(prim, cache):
    if not prim or not prim.IsA(UsdGeom.Xformable):
        raise ValueError(f"Missing composed transformable prim: {prim}")
    matrix = cache.GetLocalToWorldTransform(prim)
    # USD uses row vectors. Columns of the returned matrix are unit world axes
    # of the prim; uniform scale is removed, but the scaled world origin is kept.
    axes = [matrix.TransformDir(Gf.Vec3d(*(int(i == j) for i in range(3))))
            for j in range(3)]
    scales = [axis.GetLength() for axis in axes]
    if min(scales) <= 0:
        raise ValueError(f"Zero scale at {prim.GetPath()}: {scales}")
    # GUI edits of a copied camera can leave non-uniform visual scale on its
    # xform.  Camera/LiDAR calibration is rigid: retain the origin and
    # normalise the three direction axes, while still rejecting a real shear.
    axes = [axis / scale for axis, scale in zip(axes, scales)]
    if any(abs(Gf.Dot(axes[i], axes[j])) > 1e-6
           for i in range(3) for j in range(i)):
        raise ValueError(f"Sheared sensor pose at {prim.GetPath()}")
    return (list(matrix.ExtractTranslation()),
            [[axes[j][i] for j in range(3)] for i in range(3)])


def inspect_stage(stage, *, lidar_path="/Root/Car/lidar/sensor",
                  camera_root="/Root/Car/cameras"):
    """Return metric LiDAR-to-camera calibration from composed USD transforms.

    ``lidar_path`` and ``camera_root`` make the helper usable for a derived
    scene with a different vehicle, provided it contains ``Front``, ``Left``,
    and ``Right`` camera prims.  The returned rotation and translation use the
    same LiDAR-to-ROS-optical convention as ``IsaacSimCalibration.hpp``.
    """
    if not stage:
        raise ValueError("No USD stage loaded")
    cache = UsdGeom.XformCache()
    meters = UsdGeom.GetStageMetersPerUnit(stage)
    lidar_position, lidar_rotation = rigid_pose(stage.GetPrimAtPath(lidar_path), cache)
    cameras = {}
    for name in ("Front", "Left", "Right"):
        path = f"{camera_root}/{name}"
        position, rotation = rigid_pose(stage.GetPrimAtPath(path), cache)
        # R_optical_lidar = diag(1,-1,-1) * R_world_camera.T * R_world_lidar
        signs = (1, -1, -1)
        r = [[signs[i] * sum(rotation[k][i] * lidar_rotation[k][j]
                            for k in range(3)) for j in range(3)] for i in range(3)]
        t = [signs[i] * sum(rotation[k][i] *
                           (lidar_position[k] - position[k]) * meters
                           for k in range(3)) for i in range(3)]
        # Camera origin in metric LiDAR coordinates (useful for independent tests).
        center = [sum(lidar_rotation[k][i] * (position[k] - lidar_position[k]) * meters
                      for k in range(3)) for i in range(3)]
        if not all(math.isfinite(v) for row in r for v in row):
            raise ValueError(f"Invalid rotation at {path}")
        cameras[name.lower()] = {"prim": path, "rotation": r, "translation": t,
                                 "camera_origin_in_lidar_m": center}
    return {"lidar_prim": lidar_path, "camera_root": camera_root,
            "meters_per_unit": meters, "cameras": cameras}


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene")
    parser.add_argument("--lidar-path", default="/Root/Car/lidar/sensor")
    parser.add_argument("--camera-root", default="/Root/Car/cameras")
    args = parser.parse_args()
    print(json.dumps(inspect_stage(
        Usd.Stage.Open(args.scene), lidar_path=args.lidar_path,
        camera_root=args.camera_root), indent=2))
