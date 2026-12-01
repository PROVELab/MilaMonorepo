import glob
from itertools import islice

import numpy as np
import open3d as o3d
import ouster.sdk.core as core
from ouster.sdk import open_source

# find the downloaded Ouster recording in this folder
osf_path = glob.glob("OS-0-128*.osf")[0]
print("Opening", osf_path)

# open it (the sensor settings are stored inside the OSF file)
source = open_source(osf_path)
info = source.sensor_info[0]

# take the 20th frame set of the recording, then its first real frame
frame_set = next(islice(iter(source), 20, None))
frame = next(f for f in frame_set if f is not None)

# the SDK converts the frame to x, y, z points in meters, using the real beam angles
xyz = core.XYZLut(info)(frame)
points = xyz.reshape(-1, 3)

# drop empty readings, which come back as exactly (0, 0, 0)
points = points[np.any(points != 0, axis=1)]
print("Loaded", len(points), "points")

# same coloring as before: blue = close, red = far
distances = np.linalg.norm(points, axis=1)
t = np.clip(distances / np.percentile(distances, 95), 0, 1)
colors = np.stack([t, np.full_like(t, 0.2), 1 - t], axis=1)

cloud = o3d.geometry.PointCloud()
cloud.points = o3d.utility.Vector3dVector(points)
cloud.colors = o3d.utility.Vector3dVector(colors)
o3d.visualization.draw_geometries([cloud])