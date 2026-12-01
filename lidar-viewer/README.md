# LiDAR Visualization: Initial Design

Author: Rayan Khan

## Goal

Display the OS1 SR LiDAR point cloud in real time on any team member's computer, as a standalone Python program separate from the Linux-only user dashboard.

Sensor: Ouster OS1 SR, 128 channels (per Torrey), 42.4° vertical FOV.

## Architecture

1. The OS1 SR sends UDP packets over Gigabit Ethernet to the AGX Orin (LiDAR on port 7502, IMU on port 7503, per Rohith's writeup).
2. The Orin uses the Ouster SDK to compress each scan into an efficient file format (per Torrey; likely OSF, not yet confirmed) and sends it over wifi to the viewer computer.
3. A Python receiver on the viewer computer receives the compressed scans.
4. The receiver decodes them with the Ouster SDK, which converts each scan into (x, y, z) points in meters using the sensor's calibration and beam angles.
5. An Open3D viewer displays the points, colored by distance (blue = close, red = far), and refreshes each time a new scan arrives.

## What's built and tested

- fake_lidar.py: generates a fake 128-channel scan of a room and shows it in the viewer.
- view_sample.py: loads the real Ouster sample points from David's branch (sample_points.ply) into the same viewer.
- view_osf.py: opens a real Ouster OSF recording with the Ouster SDK (2.0.0), converts one scan to x, y, z points, and shows it in the viewer. Tested on an OS0-128 sample recording from Ouster Studio, read from disk.
- Distance-based color coding in all three viewers.
- Reviewed David's point-map-dashboard branch: a static sample point cloud renders next to the car model on the user dashboard (single color, hard-coded scale, no live data). The sample points come from a real Ouster Studio capture (per David).

## Not tested yet

- A file produced by the Orin, a live stream over wifi, the OS1 SR specifically, or anything running on a Jetson.

## What's next

- Play frames in sequence in one window (a live-updating viewer).
- Confirm the file format with Torrey, and test on a short recording from the real sensor.
- Decide with the telemetry owner whether the Java telemetry dashboard launches this program or whether they run side by side.

## Porting from Raspberry Pi to AGX Orin

Both are ARM64 Linux, so the Tauri app and a Python viewer should mostly carry over. [Not tested yet.] Needs a test build on the Orin, and watch the GPU/rendering settings David hit (he needed WEBKIT_DISABLE_DMABUF_RENDERER=1 on his machine).

## How to run

Python 3.9 virtual environment with: pip install open3d numpy ouster-sdk

- python3 fake_lidar.py
- python3 view_sample.py (needs sample_points.ply from David's branch in the same folder)
- python3 view_osf.py (needs an Ouster OSF sample recording in the same folder)

## Sample data

The recordings are not stored in this repo. Download them from Ouster's sample data page: https://docs.ouster.com/sdk-docs/getting-started/download_data.html (CC BY-NC-SA license). Choose the OSF format.
