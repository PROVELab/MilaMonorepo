#!/usr/bin/env python3
"""Serve the live Path-Creation object-grid image in a browser."""

from __future__ import annotations

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class ObjectGridViewer(Node):
    def __init__(self) -> None:
        super().__init__("path_creation_object_grid_viewer")
        topic = self.declare_parameter("image_topic", "/path_creation/object_grid_image").value
        self.port = int(self.declare_parameter("port", 8766).value)
        self._jpeg: bytes | None = None
        self._lock = threading.Lock()
        self.create_subscription(Image, topic, self.on_image, 10)
        self.get_logger().info(f"Waiting for {topic}; browser viewer will use port {self.port}")

    def on_image(self, message: Image) -> None:
        if message.encoding.lower() != "bgr8" or message.step < message.width * 3:
            self.get_logger().warn("Expected bgr8 object-grid image", throttle_duration_sec=5.0)
            return
        try:
            data = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
            bgr = data[:, : message.width * 3].reshape(message.height, message.width, 3)
            # Nearest-neighbor scaling preserves individual occupancy cells.
            scale = max(1, min(8, 800 // max(message.width, message.height)))
            display = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
            ok, encoded = cv2.imencode(".jpg", display)
            if ok:
                with self._lock:
                    self._jpeg = encoded.tobytes()
        except (ValueError, cv2.error) as error:
            self.get_logger().warn(f"Could not render object grid: {error}", throttle_duration_sec=5.0)

    def jpeg(self) -> bytes | None:
        with self._lock:
            return self._jpeg


def make_handler(viewer: ObjectGridViewer):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format: str, *_args: object) -> None:
            pass

        def do_GET(self) -> None:  # noqa: N802
            if self.path == "/":
                page = b"""<!doctype html><title>Path-Creation Object Grid</title>
<body style='margin:0;background:#202020;color:#eee;font-family:sans-serif;text-align:center'>
<h2>Path-Creation Object Grid</h2><p>Gray: free background &middot; Blue: fused object footprint</p>
<img src='/stream' style='image-rendering:pixelated;max-width:95vw;max-height:80vh'></body>"""
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
                return
            if self.path != "/stream":
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            try:
                while rclpy.ok():
                    jpeg = viewer.jpeg()
                    if jpeg is None:
                        time.sleep(0.1)
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def main() -> None:
    rclpy.init()
    viewer = ObjectGridViewer()
    spin = threading.Thread(target=rclpy.spin, args=(viewer,), daemon=True)
    spin.start()
    server = ThreadingHTTPServer(("0.0.0.0", viewer.port), make_handler(viewer))
    print(f"Object-grid viewer: http://0.0.0.0:{viewer.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        viewer.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
