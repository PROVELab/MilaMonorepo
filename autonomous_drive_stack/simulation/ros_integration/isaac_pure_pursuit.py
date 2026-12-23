"""Run in the Jazzy Pixi environment on the same Linux host as Isaac Sim."""

import math
import socket
import struct
import time
from pathlib import Path as FilePath

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from pursuit_branch.path import Path
from pursuit_branch.pure_pursuit import PurePursuit, PurePursuitConfig

PACKET = struct.Struct("!4sQddd")
ADDRESS = ("127.0.0.1", 17436)
BRAKE = (0.0, 0.0, 1.0)
MAX_SPEED_MPS = 1.0


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rear_axle(message, meters_per_unit, rear_in_root):
    p = message.pose.position
    q = message.pose.orientation
    position = meters_per_unit * np.array([p.x, p.y, p.z])
    quat = np.array([q.x, q.y, q.z, q.w])
    norm = float(np.linalg.norm(quat))
    if not np.isfinite(position).all() or not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("invalid pose")
    v = quat[:3] / norm
    w = quat[3] / norm
    cross = np.cross(v, rear_in_root)
    rear = position + rear_in_root + 2.0 * (w * cross + np.cross(v, cross))
    yaw = math.atan2(2.0 * (w * v[2] + v[0] * v[1]),
                     1.0 - 2.0 * (v[1] ** 2 + v[2] ** 2))
    return rear[:2], yaw


def track(controller, rear, yaw, speed, target_speed, dt):
    path = controller.path
    nearest = path.nearest_index(*rear, start=controller.state.last_nearest)
    remaining = path.length - path.s[nearest]
    end_distance = float(np.linalg.norm(path.xy[-1] - rear))
    if remaining < 1.0 and end_distance < 0.45:
        return BRAKE, "path end"
    if np.linalg.norm(path.xy[nearest] - rear) > 1.0:
        return BRAKE, "rear axle too far from path"

    # Shrink the branch's 3 m minimum near the endpoint of a short replan.
    short_horizon = max(0.3, 0.8 * end_distance)
    if remaining < 4.0:
        controller.cfg.ld_min = min(3.0, short_horizon)
        controller.cfg.ld_max = min(15.0, short_horizon)
    else:
        controller.cfg.ld_min = 3.0
        controller.cfg.ld_max = 15.0

    steer, debug = controller.step(*rear, yaw, speed, dt)
    if debug.goal_xy is None or controller.state.finished:
        return BRAKE, "path exhausted"
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    if np.dot(debug.goal_xy - rear, forward) <= 0.0:
        return BRAKE, "lookahead point behind the car"

    desired = min(target_speed, max(0.20, 0.55 * remaining))
    error = desired - speed
    throttle = min(0.28, 0.035 + 0.27 * error) if error > 0.03 else 0.0
    brake = min(1.0, -0.8 * error) if error < -0.08 else 0.0
    if speed > MAX_SPEED_MPS + 0.20:
        return BRAKE, "speed above simulation test cap"
    return (steer, throttle, brake), f"xte={debug.cross_track:+.2f} m"


class IsaacPursuit(Node):
    def __init__(self):
        super().__init__("isaac_pure_pursuit")
        map_file = self.declare_parameter("map_file", "").value
        self.declare_parameter("target_speed_mps", 0.75)
        self.declare_parameter("armed", False)

        lines = FilePath(map_file).read_text().splitlines()
        if len(lines) != 13 or lines[0] != "MILA_WORLD_V1":
            raise ValueError("Expected map_world.txt from the moving planner export.")
        self.meters = float(lines[2].split()[0])
        self.rear_in_root = np.array([float(v) for v in lines[-1].split()])
        if (not math.isfinite(self.meters) or self.meters <= 0
                or self.rear_in_root.shape != (3,)
                or not np.isfinite(self.rear_in_root).all()):
            raise ValueError("Invalid rear-axle calibration in map_world.txt.")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.pose = None
        self.path = None
        self.controller = None
        self.last_steer = 0.0
        self.last_control_stamp = None
        self.last_log = 0.0
        self.sub_pose = self.create_subscription(
            PoseStamped, "/ground_truth/pose", self.on_pose, qos_profile_sensor_data)
        self.sub_path = self.create_subscription(
            PathMsg, "/planner/moving_path", self.on_path, 1)
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info("Waiting for world path and pose. Starts disarmed.")

    def on_pose(self, message):
        if message.header.frame_id != "world":
            self.pose = None
            return
        try:
            xy, yaw = rear_axle(message, self.meters, self.rear_in_root)
        except ValueError:
            self.pose = None
            return

        stamp = stamp_ns(message.header.stamp)
        now = time.monotonic()
        speed = None
        if self.pose is not None:
            old_stamp, _, old_xy, _, old_speed = self.pose
            dt = (stamp - old_stamp) * 1e-9
            if dt < 0.0:
                self.path = None
                self.controller = None
                self.last_control_stamp = None
                self.set_parameters([Parameter("armed", value=False)])
                self.send(BRAKE)
                self.get_logger().info("Simulation time reset. Disarmed.")
            elif dt == 0.0:
                return
            elif dt <= 0.25:
                forward = np.array([math.cos(yaw), math.sin(yaw)])
                instantaneous = float(np.dot(xy - old_xy, forward) / dt)
                speed = instantaneous if old_speed is None else 0.5 * (old_speed + instantaneous)
        self.pose = (stamp, now, xy, yaw, speed)

    def on_path(self, message):
        if (message.header.frame_id != "world" or len(message.poses) < 2
                or any(p.header.frame_id not in ("", "world") for p in message.poses)):
            self.path = None
            self.controller = None
            self.send(BRAKE)
            return

        xy = np.array([(p.pose.position.x, p.pose.position.y) for p in message.poses])
        if not np.isfinite(xy).all():
            self.path = None
            self.controller = None
            self.send(BRAKE)
            return
        keep = np.r_[True, np.linalg.norm(np.diff(xy, axis=0), axis=1) > 1e-5]
        if np.count_nonzero(keep) < 2:
            self.path = None
            self.controller = None
            self.send(BRAKE)
            return

        path = Path(xy[keep]).resample(0.10)
        self.controller = PurePursuit(path, PurePursuitConfig(goal_tolerance=0.45))
        # The planner re-roots each new path at the current car pose.
        # Reset waypoint indices while preserving applied steering for slew limiting.
        self.controller.state.last_steer = self.last_steer
        self.path = (stamp_ns(message.header.stamp), time.monotonic())

    def send(self, controls):
        try:
            self.sock.sendto(PACKET.pack(b"MPP1", time.monotonic_ns(), *controls), ADDRESS)
        except OSError as exc:
            self.get_logger().warn(f"Could not send to Isaac: {exc}", throttle_duration_sec=2.0)

    def tick(self):
        now = time.monotonic()
        controls = BRAKE
        note = "waiting for usable world path and pose"
        armed = self.get_parameter("armed").value
        pose = self.pose
        path = self.path
        if pose is not None and now - pose[1] > 0.60:
            if armed:
                self.set_parameters([Parameter("armed", value=False)])
                armed = False
                note = "pose stream stopped; disarmed"
        elif pose is not None and path is not None and self.controller is not None:
            stamp, _, rear, yaw, speed = pose
            path_stamp, received = path
            age = (stamp - path_stamp) * 1e-9
            if speed is not None and -0.06 <= age <= 1.0 and now - received <= 1.5:
                request = self.get_parameter("target_speed_mps").value
                if math.isfinite(request) and request > 0.0:
                    previous = self.last_control_stamp
                    dt = 0.05 if previous is None else min(0.10, max(0.0, (stamp - previous) * 1e-9))
                    self.last_control_stamp = stamp
                    proposal, detail = track(
                        self.controller, rear, yaw, speed, min(MAX_SPEED_MPS, request), dt)
                    controls = proposal if armed else BRAKE
                    note = (f"{detail}, speed={speed:.2f} m/s, "
                            f"steer={math.degrees(proposal[0]):+.1f} deg, "
                            f"throttle={controls[1]:.2f}, brake={controls[2]:.2f}")
            else:
                note = "waiting for fresh path and advancing pose"

        self.last_steer = controls[0]
        if self.controller is not None:
            self.controller.state.last_steer = self.last_steer
        self.send(controls)
        if now - self.last_log >= 1.0:
            self.last_log = now
            self.get_logger().info(f"{'ARMED' if armed else 'DISARMED'}: {note}")


def main():
    rclpy.init()
    node = None
    try:
        node = IsaacPursuit()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.send(BRAKE)
            node.sock.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
