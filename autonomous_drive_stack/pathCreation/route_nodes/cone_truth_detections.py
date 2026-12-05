#!/usr/bin/env python3
"""Stand-in for sensor fusion: publish Map_manual's known cones as detections.

    /ground_truth/pose  (geometry_msgs/PoseStamped, frame "world", pose of /Mila/Mila_Root)
        -> /fusion/detections  (vision_msgs/Detection3DArray, frame "Ouster")

Publishes exactly what their fusion node publishes: one Detection3DArray per
update, every detection in the flipped Ouster frame (car forward = -X, left = -Y),
same stamp as the array, identity orientation, zero size (the object grid clamps
it to minimum_object_dimension). Only cones a forward sensor could see are sent
(0 to 20 m ahead, within 12 m to either side).

Stamps are copied from /ground_truth/pose, so they line up with the goal that
mila_map_goal_to_ouster publishes from the same pose (the live planner rejects a
grid and goal more than 0.5 s apart).

This SKIPS the cameras, YOLO and lidar: say so if you demo with it.

Run (ROS 2 sourced):  python3 cone_truth_detections.py
Optional:             --ros-args -p cones_csv:=path/to/cones.csv -p rate_hz:=10.0
"""
import csv
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

# Lidar pose in Mila_Root after the 180 deg flip (measured from Map_manual).
LIDAR_MOUNT = (0.024, 0.001, math.pi)

# Map_manual cone course, world x, y (m). Same as control/isaac/map_manual_cones.csv.
MAP_MANUAL_CONES = [
    (28.30, -15.71), (28.30, -10.21), (26.30, -15.71), (26.30, -10.21),
    (22.55, -13.98), (25.30, -9.21), (19.54, -10.96), (24.30, -8.21),
] + [(x, row - 0.21) for row in range(-7, 20, 2) for x in (17.8, 23.3)]   # the two long rows


def load_cones(path):
    with open(path) as f:
        return [(float(r["x"]), float(r["y"])) for r in csv.DictReader(f)]


def world_to_ouster(cx, cy, rx, ry, ryaw, mount=LIDAR_MOUNT):
    """Cone (world) -> Ouster frame, given the Mila_Root pose (world)."""
    mx, my, myaw = mount
    c, s = math.cos(ryaw), math.sin(ryaw)
    lx, ly = rx + c * mx - s * my, ry + s * mx + c * my   # lidar position in world
    lyaw = ryaw + myaw
    dx, dy = cx - lx, cy - ly
    cl, sl = math.cos(lyaw), math.sin(lyaw)
    return cl * dx + sl * dy, -sl * dx + cl * dy


class ConeTruthDetections(Node):
    def __init__(self):
        super().__init__("cone_truth_detections")
        path = self.declare_parameter("cones_csv", "").value
        self.frame = self.declare_parameter("frame_id", "Ouster").value
        self.period = 1.0 / float(self.declare_parameter("rate_hz", 10.0).value)
        self.range = float(self.declare_parameter("max_range_m", 20.0).value)
        self.half_width = float(self.declare_parameter("half_width_m", 12.0).value)
        self.cones = load_cones(path) if path else MAP_MANUAL_CONES
        self.pub = self.create_publisher(Detection3DArray, "/fusion/detections", 10)
        self.create_subscription(PoseStamped, "/ground_truth/pose", self.on_pose, qos_profile_sensor_data)
        self.last_t = None
        self.count = 0
        self.get_logger().info(
            f"{len(self.cones)} cones -> /fusion/detections (frame '{self.frame}', {1/self.period:.0f} Hz sim time)")

    def on_pose(self, m: PoseStamped):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_t is not None and 0.0 <= t - self.last_t < self.period:
            return
        self.last_t = t
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rx, ry = m.pose.position.x, m.pose.position.y
        car_c, car_s = math.cos(yaw), math.sin(yaw)

        out = Detection3DArray()
        out.header.stamp = m.header.stamp
        out.header.frame_id = self.frame
        for cx, cy in self.cones:
            ahead = (cx - rx) * car_c + (cy - ry) * car_s
            side = -(cx - rx) * car_s + (cy - ry) * car_c
            if not (0.0 < ahead < self.range and abs(side) < self.half_width):
                continue
            ox, oy = world_to_ouster(cx, cy, rx, ry, yaw)
            d = Detection3D()
            d.header = out.header
            d.bbox.center.position.x = ox
            d.bbox.center.position.y = oy
            d.bbox.center.position.z = -1.0
            d.bbox.center.orientation.w = 1.0
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = "traffic_cone"
            h.hypothesis.score = 1.0
            d.results.append(h)
            out.detections.append(d)
        self.pub.publish(out)
        if self.count == 0:
            self.get_logger().info(f"first array: {len(out.detections)} cones in view at ({rx:.2f}, {ry:.2f})")
        self.count += 1


def main():
    rclpy.init()
    node = ConeTruthDetections()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
