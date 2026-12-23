from math import ceil, floor
from pathlib import Path

import omni.usd
from pxr import Gf, UsdGeom

stage = omni.usd.get_context().get_stage()
if not stage or stage.GetRootLayer().GetDisplayName() != "Map.usda":
    raise RuntimeError("Open the integration Map.usda.")
if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
    raise RuntimeError("Expected a Z-up stage.")

cache = UsdGeom.XformCache()
meters = UsdGeom.GetStageMetersPerUnit(stage)
root = "/Mila/Mila_Root"


def prim(path):
    result = stage.GetPrimAtPath(path)
    if not result:
        raise RuntimeError(f"Missing prim {path}")
    return result


def matrix(path):
    return cache.GetLocalToWorldTransform(prim(path))


def axes(transform):
    return [transform.TransformDir(axis).GetNormalized() for axis in (
        Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1)
    )]


floor_path = "/ParkingLot/Surface"
surface = UsdGeom.Cube(prim(floor_path))
if not surface:
    raise RuntimeError(f"Expected a USD Cube at {floor_path}.")
half = float(surface.GetSizeAttr().Get()) / 2.0
surface_world = matrix(floor_path)
corners = [surface_world.Transform(Gf.Vec3d(x, y, half)) * meters
           for x, y in ((-half, -half), (half, -half), (half, half), (-half, half))]
floor_z = sum(point[2] for point in corners) / len(corners)
polygon = [(point[0], point[1]) for point in corners]
polygon.append(polygon[0])

resolution = 0.5
xs, ys = zip(*polygon)
origin_x = (floor(min(xs) / resolution) - 1) * resolution
origin_y = (floor(min(ys) / resolution) - 1) * resolution
width = ceil((max(xs) - origin_x) / resolution) + 1
height = ceil((max(ys) - origin_y) / resolution) + 1

targets = prim("/Graph/Ouster/RenderProduct").GetRelationship(
    "inputs:cameraPrim").GetForwardedTargets()
if len(targets) != 1:
    raise RuntimeError("Expected one LiDAR target on the Ouster render product.")
root_world = matrix(root)
lidar_world = matrix(targets[0])
root_origin = root_world.ExtractTranslation()
root_axes = axes(root_world)
lidar_axes = axes(lidar_world)
rear_world = (
    matrix(root + "/wheel_RL").ExtractTranslation()
    + matrix(root + "/wheel_RR").ExtractTranslation()
) * 0.5


def point_in_root(point):
    delta = (point - root_origin) * meters
    return [Gf.Dot(axis, delta) for axis in root_axes]


root_from_lidar = [[Gf.Dot(row, col) for col in lidar_axes] for row in root_axes]


def numbers(values):
    return " ".join(f"{value:.16g}" for value in values)


lines = ["MILA_WORLD_V1", numbers((width, height, resolution, origin_x, origin_y)),
         numbers((meters, floor_z))]
lines.extend(numbers(vertex) for vertex in polygon)
lines.extend(numbers(row) for row in root_from_lidar)
lines.append(numbers(point_in_root(lidar_world.ExtractTranslation())))
lines.append(numbers(point_in_root(rear_world)))

output = Path.home() / "mila-ros-integration" / "map_world.txt"
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text("\n".join(lines) + "\n", encoding="utf-8")
print(f"Exported {floor_path} in world coordinates to {output}")
print(f"World grid: {width} x {height} at {resolution} m")
print(f"LiDAR mount: {targets[0]}")
