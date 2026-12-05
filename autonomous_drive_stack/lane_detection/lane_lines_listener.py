#!/usr/bin/env python3
"""
lane_lines_listener.py -- example CONSUMER of the lane_lines/v1 topic (template for the sensor fusion team).

Subscribes to  <ns>/lane_clr/lines  (std_msgs/String, JSON) and rebuilds the lines from the message alone:
  * prints a one-line summary per message
  * publishes  <ns>/lane_clr/bev  (sensor_msgs/Image): a top-down view drawn from 'ground_xy'
    -> if this picture matches the camera view, the message carries enough to recreate the lines.

usage:  python3 lane_lines_listener.py --ros-args -r __ns:=/front

lane_lines/v1 message (one per camera frame):
  schema, source, camera, frame_id, stamp{sec,nanosec}  -- stamp = the camera image this came from
  image{width,height}            pixel coordinates refer to this image size (origin top-left, u right, v down)
  intrinsics{fx,fy,cx,cy}         camera matrix of that image
  camera_pose_base_link{x,y,z,yaw_deg,pitch_deg}   camera mount (x fwd, y left, z up; pitch + = nose down)
  held                            true = detection lost, these are the last good lines (repeated)
  lanes[]: id, role ('left' | 'right' | 'other'), score (0..1 or null),
           pixels   [[u,v], ...]  N points evenly spaced along the line (default 20)
           ground_xy[[x,y] | null, ...]  same points on flat ground in base_link metres (null = above horizon)
"""
import json

import cv2
import numpy as np

try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError:          # lets render_bev() be tested without ROS
    Node = object

ROLE_COLOR = {'left': (60, 60, 255), 'right': (255, 160, 40), 'other': (0, 220, 255)}   # BGR


def render_bev(msg: dict, x_max=30.0, y_half=10.0, px_per_m=20) -> np.ndarray:
    """Top-down view: car at the bottom centre, x forward = up, y left = left."""
    W, H = int(2 * y_half * px_per_m), int(x_max * px_per_m)
    img = np.full((H, W, 3), 30, np.uint8)
    to_px = lambda x, y: (int(round(W / 2 - y * px_per_m)), int(round(H - x * px_per_m)))
    for m in range(5, int(x_max) + 1, 5):                       # 5 m grid
        cv2.line(img, (0, H - m * px_per_m), (W, H - m * px_per_m), (55, 55, 55), 1)
        cv2.putText(img, f'{m} m', (4, H - m * px_per_m - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (120, 120, 120), 1)
    cv2.line(img, (W // 2, 0), (W // 2, H), (55, 55, 55), 1)
    for lane in msg.get('lanes', []):
        pts = [to_px(*p) for p in lane['ground_xy'] if p is not None]
        if len(pts) >= 2:
            col = ROLE_COLOR.get(lane['role'], (200, 200, 200))
            cv2.polylines(img, [np.array(pts, np.int32).reshape(-1, 1, 2)], False, col, 2)
            for q in pts:
                cv2.circle(img, q, 3, col, -1)
    cv2.rectangle(img, (W // 2 - 8, H - 18), (W // 2 + 8, H), (230, 230, 230), -1)   # the car
    txt = f"{msg.get('camera', '?')} | {len(msg.get('lanes', []))} lines" + (' | HELD' if msg.get('held') else '')
    cv2.putText(img, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
    return img


class LaneLinesListener(Node):
    def __init__(self):
        super().__init__('lane_lines_listener')
        self.create_subscription(String, 'lane_clr/lines', self.on_lines, 10)
        self.bev_pub = self.create_publisher(Image, 'lane_clr/bev', 1)
        self.get_logger().info(f'listening on {self.resolve_topic_name("lane_clr/lines")}')

    def on_lines(self, m):
        msg = json.loads(m.data)
        if msg.get('schema') != 'lane_lines/v1':
            self.get_logger().warn(f"unknown schema {msg.get('schema')}", throttle_duration_sec=5.0)
            return
        summary = ', '.join(f"{l['role']}({l['score']}, {len(l['pixels'])} pts)" for l in msg['lanes']) or 'none'
        self.get_logger().info(f"{msg['camera']} t={msg['stamp']['sec']}.{msg['stamp']['nanosec']:09d} "
                               f"lines: {summary}", throttle_duration_sec=1.0)
        bev = render_bev(msg)
        out = Image()
        out.header.frame_id = 'base_link'
        out.header.stamp.sec, out.header.stamp.nanosec = msg['stamp']['sec'], msg['stamp']['nanosec']
        out.height, out.width = bev.shape[:2]
        out.encoding, out.step = 'bgr8', out.width * 3
        out.data = bev.tobytes()
        self.bev_pub.publish(out)


def main():
    rclpy.init()
    node = LaneLinesListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
