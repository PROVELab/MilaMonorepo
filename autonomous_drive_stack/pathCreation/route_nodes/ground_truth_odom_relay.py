#!/usr/bin/env python3
"""World-frame /ground_truth/odom for the localization ESKF on Map_manual.

    /ground_truth/pose  (geometry_msgs/PoseStamped, frame "world", pose of /Mila/Mila_Root)
        -> /ground_truth/odom  (nav_msgs/Odometry, frame "world", child "base_link")

Why not their setup_localization_publishers.py graph: Isaac's Compute Odometry
node reports position relative to where the car SPAWNED. Their filter treats
/ground_truth/odom as Isaac world (ENU), which only holds when the car spawns at
the origin facing +X. On Map_manual it spawns at (20.24, 16.99) facing -Y, so
their graph would put the filter, and every waypoint, in the wrong frame.

mila_localization_ros only reads the position and stamp from this message (it
makes the simulated RTK fix and works out velocity itself), so the pose is all
that needs to be right. Stamps are copied so they stay on sim time with /imu.

Run (ROS 2 sourced):  python3 ground_truth_odom_relay.py
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class GroundTruthOdomRelay(Node):
    def __init__(self):
        super().__init__("ground_truth_odom_relay")
        self.pub = self.create_publisher(Odometry, "/ground_truth/odom", 10)
        self.create_subscription(PoseStamped, "/ground_truth/pose", self.on_pose, qos_profile_sensor_data)
        self.count = 0
        self.get_logger().info("relaying /ground_truth/pose -> /ground_truth/odom (world frame)")

    def on_pose(self, m: PoseStamped):
        out = Odometry()
        out.header.stamp = m.header.stamp
        out.header.frame_id = "world"
        out.child_frame_id = "base_link"
        out.pose.pose = m.pose
        self.pub.publish(out)
        if self.count == 0:
            p = m.pose.position
            self.get_logger().info(f"first odom relayed: ({p.x:.2f}, {p.y:.2f})")
        self.count += 1


def main():
    rclpy.init()
    node = GroundTruthOdomRelay()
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
