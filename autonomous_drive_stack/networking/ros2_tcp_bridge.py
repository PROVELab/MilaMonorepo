"""Forward ROS 2 messages over TCP.

Simulation machine: python3 ros2_tcp_bridge.py send
Jetson:             python3 ros2_tcp_bridge.py receive

The simulation machine listens.
The Jetson connects and receives camera images and ground truth.
"""

import argparse
import cv2
import numpy as np
import socket
import struct
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray


# Network configuration
DEFAULT_HOST = "100.99.16.110"
DEFAULT_PORT = 9000

# Camera configuration
CAMERAS = ("front", "left", "right")
NUM_CAMERAS = len(CAMERAS)

JPEG_QUALITY = 85
MAX_PENDING = 60
MAX_MESSAGE = 32 * 1024 * 1024

# Source topic, destination topic, message type
TOPICS = [
    (
        f"/benchmark_camera/{cam}/image_raw",
        f"/camera/{cam}/image_raw",
        Image
    )
    for cam in CAMERAS
] + [
    (
        f"/ground_truth/{cam}",
        f"/ground_truth/{cam}",
        Detection2DArray
    )
    for cam in CAMERAS
]


def read_exact(sock, count):
    """Receive exactly count bytes from TCP."""
    parts = bytearray()

    while len(parts) < count:
        chunk = sock.recv(count - len(parts))

        if not chunk:
            raise ConnectionError("Connection closed")

        parts.extend(chunk)

    return bytes(parts)


def compress_image(message):
    """Compress an RGB ROS image into JPEG."""
    if message.encoding != "rgb8":
        return False

    frame = np.frombuffer(
        message.data, dtype=np.uint8
    ).reshape(message.height, message.step)

    frame = frame[:, :message.width * 3].reshape(
        message.height, message.width, 3
    )

    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

    ok, encoded = cv2.imencode(
        ".jpg",
        frame,
        [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
    )

    if not ok:
        return False

    message.data = encoded.tobytes()
    message.encoding = "jpeg"

    return True


def decompress_image(message):
    """Convert a JPEG back into a normal ROS RGB image."""
    frame = cv2.imdecode(
        np.frombuffer(message.data, dtype=np.uint8),
        cv2.IMREAD_COLOR
    )

    if frame is None:
        return False

    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    message.height, message.width = frame.shape[:2]
    message.encoding = "rgb8"
    message.step = message.width * 3
    message.data = frame.tobytes()

    return True


def send_mode(host, port):
    """Run on the Isaac Sim computer."""
    rclpy.init()
    node = Node("isaac_tcp_sender")

    outgoing = {}
    pending = {}
    lock = threading.Condition()
    next_index = 0

    def make_callback(index):
        def callback(message):

            # Compress camera images
            if isinstance(message, Image):
                if not compress_image(message):
                    return

            # Convert ROS message into bytes
            packet = serialize_message(message)

            if len(packet) > MAX_MESSAGE:
                return

            camera = index % NUM_CAMERAS

            stamp = (
                message.header.stamp.sec,
                message.header.stamp.nanosec
            )

            with lock:
                key = (camera, stamp)

                pair = pending.setdefault(key, {})
                pair[index] = packet

                gt_index = camera + NUM_CAMERAS

                # Wait until image and ground truth match
                if camera in pair and gt_index in pair:
                    outgoing[camera] = (
                        pair[camera],
                        pair[gt_index]
                    )

                    del pending[key]
                    lock.notify()

                # Prevent unlimited memory growth
                while len(pending) > MAX_PENDING:
                    del pending[next(iter(pending))]

        return callback

    # Subscribe to all camera and ground-truth topics
    subscriptions = [
        node.create_subscription(
            msg_type,
            src,
            make_callback(i),
            qos_profile_sensor_data
        )
        for i, (src, _, msg_type) in enumerate(TOPICS)
    ]

    # Process ROS messages in a background thread
    threading.Thread(
        target=rclpy.spin,
        args=(node,),
        daemon=True
    ).start()

    # Start TCP server on the simulation computer
    with socket.socket(
        socket.AF_INET, socket.SOCK_STREAM
    ) as server:

        server.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_REUSEADDR,
            1
        )

        server.bind((host, port))
        server.listen(1)
        server.settimeout(1)

        print(
            f"Waiting for Jetson on {host}:{port}",
            flush=True
        )

        while rclpy.ok():

            try:
                conn, address = server.accept()

            except socket.timeout:
                continue

            print(
                f"Connected to Jetson: {address}",
                flush=True
            )

            with conn:
                conn.settimeout(10)

                try:
                    while rclpy.ok():

                        with lock:
                            while not outgoing and rclpy.ok():
                                lock.wait(timeout=1)

                            if not rclpy.ok():
                                break

                            # Send cameras in round-robin order
                            for offset in range(NUM_CAMERAS):
                                index = (
                                    next_index + offset
                                ) % NUM_CAMERAS

                                if index in outgoing:
                                    payload = outgoing.pop(index)

                                    next_index = (
                                        index + 1
                                    ) % NUM_CAMERAS

                                    break

                        # Send image followed by ground truth
                        for topic_index, data in (
                            (index, payload[0]),
                            (index + NUM_CAMERAS, payload[1])
                        ):
                            header = struct.pack(
                                "!BI", topic_index, len(data)
                            )

                            conn.sendall(header + data)

                except OSError as exc:
                    print(
                        f"Disconnected: {exc}. Waiting for Jetson.",
                        flush=True
                    )

                    with lock:
                        outgoing.clear()
                        pending.clear()


def receive_mode(host, port):
    """Run on the Jetson."""
    rclpy.init()
    node = Node("jetson_tcp_receiver")

    # Create local ROS publishers
    publishers = [
        node.create_publisher(
            msg_type,
            dst,
            qos_profile_sensor_data
        )
        for _, dst, msg_type in TOPICS
    ]

    # Connect to the simulation computer
    while rclpy.ok():

        try:
            print(
                f"Connecting to simulation at {host}:{port}",
                flush=True
            )

            with socket.create_connection(
                (host, port), timeout=10
            ) as sock:

                print(
                    "Connected to simulation",
                    flush=True
                )

                # Allow the simulation to remain paused
                sock.settimeout(None)

                while rclpy.ok():

                    # Read the 5-byte packet header
                    index, size = struct.unpack(
                        "!BI", read_exact(sock, 5)
                    )

                    # Validate the packet
                    if index >= len(TOPICS) or size > MAX_MESSAGE:
                        raise ValueError("Invalid bridge packet")

                    # Read and reconstruct the ROS message
                    payload = read_exact(sock, size)

                    msg = deserialize_message(
                        payload,
                        TOPICS[index][2]
                    )

                    # Restore compressed images
                    if isinstance(msg, Image):
                        if msg.encoding == "jpeg":
                            if not decompress_image(msg):
                                continue

                    # Publish the message locally
                    publishers[index].publish(msg)

        except (OSError, ValueError) as exc:
            print(
                f"Disconnected: {exc}. Retrying in 3 seconds.",
                flush=True
            )

            threading.Event().wait(3)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "mode",
        choices=["send", "receive"]
    )

    parser.add_argument(
        "--host",
        default=DEFAULT_HOST
    )

    parser.add_argument(
        "--port",
        type=int,
        default=DEFAULT_PORT
    )

    args = parser.parse_args()

    try:
        if args.mode == "send":
            send_mode(args.host, args.port)
        else:
            receive_mode(args.host, args.port)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            rclpy.shutdown()