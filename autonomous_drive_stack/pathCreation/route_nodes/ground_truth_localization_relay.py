#!/usr/bin/env python3
"""Stand-in for mila_localization_ros: republish Isaac's ground truth as localization.

    /ground_truth/pose  (geometry_msgs/PoseStamped, frame "world", pose of /Mila/Mila_Root)
        -> /localization/pose   (geometry_msgs/PoseWithCovarianceStamped, frame "map")
        -> /localization/ready  (std_msgs/Bool, latched, True)

Their localization node treats Isaac world XYZ as the map frame and reports the
pose of the same chassis prim, so downstream nodes (waypoint manager,
map-goal-to-Ouster) cannot tell the difference. This SKIPS the IMU/GPS filter:
use it to run the planning + control chain when the real localization stack is
not built or not running, and say so if you demo with it.

Run (ROS 2 sourced):  python3 ground_truth_localization_relay.py
"""
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool


class GroundTruthLocalizationRelay(Node):
    def __init__(self):
        super().__init__("ground_truth_localization_relay")
        self.in_topic = self.declare_parameter("input_topic", "/ground_truth/pose").value
        self.frame = self.declare_parameter("frame_id", "map").value
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/localization/pose", 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready_pub = self.create_publisher(Bool, "/localization/ready", latched)
        self.create_subscription(PoseStamped, self.in_topic, self.on_pose, qos_profile_sensor_data)
        self.count = 0
        self.get_logger().info(f"relaying {self.in_topic} -> /localization/pose (frame '{self.frame}')")

    def on_pose(self, m: PoseStamped):
        out = PoseWithCovarianceStamped()
        out.header.stamp = m.header.stamp          # keep sim time for grid/goal alignment
        out.header.frame_id = self.frame
        out.pose.pose = m.pose
        out.pose.covariance[0] = out.pose.covariance[7] = out.pose.covariance[14] = 1e-4
        out.pose.covariance[21] = out.pose.covariance[28] = out.pose.covariance[35] = 1e-4
        self.pub.publish(out)
        if self.count == 0:
            self.ready_pub.publish(Bool(data=True))
            p = m.pose.position
            self.get_logger().info(f"first pose relayed: ({p.x:.2f}, {p.y:.2f}) from frame '{m.header.frame_id}'")
        self.count += 1


def main():
    rclpy.init()
    node = GroundTruthLocalizationRelay()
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
