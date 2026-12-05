#!/usr/bin/env python3
"""Watch the live chain and print one status line per second, so you can see
which link breaks when the car stops.

    truth   /ground_truth/pose   stamp step (ms), speed, worst speed jump between messages
    imu     /imu_noisy           worst stamp gap (ms)
    loc     /localization/pose   rate, error vs truth (cm); ready flag
    goal    /path_creation/goal_ouster rate
    grid    /path_creation/object_grid rate
    path    /path_creation/path  poses in the last path
    plan    /path_creation/planning_status (last text)
    wp      /path_creation/waypoint_status (last text)

Run (ROS 2 sourced), leave it running while the car drives:
    python3 chain_monitor.py
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String


def t_of(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class ChainMonitor(Node):
    def __init__(self):
        super().__init__("chain_monitor")
        sd = qos_profile_sensor_data
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/ground_truth/pose", self.on_truth, sd)
        self.create_subscription(Imu, "/imu_noisy", self.on_imu, sd)
        self.create_subscription(PoseWithCovarianceStamped, "/localization/pose", self.on_loc, rel)
        self.create_subscription(Bool, "/localization/ready", self.on_ready, rel)
        self.create_subscription(PoseStamped, "/path_creation/goal_ouster", self.on_goal, latched)
        self.create_subscription(OccupancyGrid, "/path_creation/object_grid", self.on_grid, rel)
        self.create_subscription(Path, "/path_creation/path", self.on_path, QoSProfile(depth=1))
        self.create_subscription(String, "/path_creation/planning_status", self.on_plan, QoSProfile(depth=1))
        self.create_subscription(String, "/path_creation/waypoint_status", self.on_wp, latched)
        self.truth = []          # (t, x, y) recent
        self.reset()
        self.ready = None
        self.plan = "-"
        self.wp = "-"
        self.path_len = None
        self.create_timer(1.0, self.report)
        print("  truth: step_ms speed jump | imu gap_ms | loc n err_cm ready | goal grid path | plan | waypoint")

    def reset(self):
        self.n = dict(truth=0, imu=0, loc=0, goal=0, grid=0, path=0)
        self.step_max = 0.0
        self.jump_max = 0.0
        self.imu_gap = 0.0
        self.err = []
        self.last_imu = None

    def on_truth(self, m):
        t, x, y = t_of(m.header), m.pose.position.x, m.pose.position.y
        if self.truth:
            t0, x0, y0 = self.truth[-1]
            if t > t0:
                self.step_max = max(self.step_max, (t - t0) * 1000)
                v = math.hypot(x - x0, y - y0) / (t - t0)
                if len(self.truth) >= 2:
                    t1, x1, y1 = self.truth[-2]
                    if t0 > t1:
                        v0 = math.hypot(x0 - x1, y0 - y1) / (t0 - t1)
                        self.jump_max = max(self.jump_max, abs(v - v0))
                self.speed = v
        self.truth = (self.truth + [(t, x, y)])[-200:]
        self.n["truth"] += 1

    def on_imu(self, m):
        t = t_of(m.header)
        if self.last_imu is not None and t > self.last_imu:
            self.imu_gap = max(self.imu_gap, (t - self.last_imu) * 1000)
        self.last_imu = t
        self.n["imu"] += 1

    def on_loc(self, m):
        self.n["loc"] += 1
        t = t_of(m.header)
        best = min(self.truth, key=lambda s: abs(s[0] - t), default=None)
        if best and abs(best[0] - t) < 0.05:
            p = m.pose.pose.position
            self.err.append(math.hypot(p.x - best[1], p.y - best[2]) * 100)

    def on_ready(self, m): self.ready = m.data
    def on_goal(self, m): self.n["goal"] += 1
    def on_grid(self, m): self.n["grid"] += 1
    def on_plan(self, m): self.plan = m.data
    def on_wp(self, m): self.wp = m.data

    def on_path(self, m):
        self.n["path"] += 1
        self.path_len = len(m.poses)

    def report(self):
        n = self.n
        err = f"{max(self.err):5.1f}" if self.err else "    -"
        speed = getattr(self, "speed", 0.0)
        print(f"  truth {n['truth']:3d}: {self.step_max:5.1f} {speed:4.1f} {self.jump_max:5.2f} | "
              f"imu {self.imu_gap:5.1f} | loc {n['loc']:3d} {err} {self.ready} | "
              f"goal {n['goal']:2d} grid {n['grid']:2d} path {n['path']:2d}({self.path_len}) | "
              f"{self.plan[:40]} | {self.wp[:40]}", flush=True)
        self.reset()


def main():
    rclpy.init()
    node = ChainMonitor()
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
