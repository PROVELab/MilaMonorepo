
import asyncio
import time

import numpy as np
import omni.kit.app
import omni.replicator.core as rep
import omni.usd

from omni.behavior.scripting.core import BehaviorScript
from pxr import Semantics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from vision_msgs.msg import (
    Detection2DArray,
    Detection2D,
    ObjectHypothesisWithPose,
)
from builtin_interfaces.msg import Time


# --------------------------------------------------
# Configuration
# --------------------------------------------------

BASE = (
    "/Mila/Mila_Root/SensorStudy/"
    "tn__SensorPlacementModel_wKG/"
    "tn__CameraPlacementStudy_wKG/"
)

CAMERAS = {
    "front": BASE + "oTo_62deg_1/Front",
    "left": BASE + "oTo_120deg/Left",
    "right": BASE + "oTo_62deg/Right",
}

WIDTH = 1280
HEIGHT = 720
PUBLISH_FPS = 30

IMAGE_PREFIX = "/benchmark_camera"
GT_PREFIX = "/ground_truth"

LOG_INTERVAL = 5.0


# --------------------------------------------------
# Label cones
# --------------------------------------------------

def label_cones(stage):

    cones_root = stage.GetPrimAtPath("/RandomCones")

    if not cones_root.IsValid():
        raise RuntimeError("RandomCones not found")

    labeled = 0

    for prim in cones_root.GetChildren():

        if not prim.GetName().startswith("Cone_"):
            continue

        sem = Semantics.SemanticsAPI.Get(
            prim, "Semantics"
        )

        if not sem:
            sem = Semantics.SemanticsAPI.Apply(
                prim, "Semantics"
            )

        sem.CreateSemanticTypeAttr().Set("class")
        sem.CreateSemanticDataAttr().Set("cone")

        labeled += 1

    print(f"Labeled {labeled} cone prims")


# --------------------------------------------------
# ROS timestamp
# --------------------------------------------------

def make_stamp():

    ns = time.time_ns()

    stamp = Time()
    stamp.sec = ns // 1_000_000_000
    stamp.nanosec = ns % 1_000_000_000

    return stamp


# --------------------------------------------------
# Convert RGB image to ROS Image
# --------------------------------------------------

def make_image(rgb_data, stamp, camera):

    pixels = np.asarray(rgb_data)

    if pixels.ndim != 3:
        return None

    if pixels.shape[2] not in (3, 4):
        return None

    if pixels.shape[0] == 0 or pixels.shape[1] == 0:
        return None

    if pixels.shape[2] == 4:
        pixels = pixels[:, :, :3]

    pixels = np.ascontiguousarray(
        pixels, dtype=np.uint8
    )

    height, width = pixels.shape[:2]

    msg = Image()

    msg.header.stamp = stamp
    msg.header.frame_id = camera

    msg.height = height
    msg.width = width
    msg.encoding = "rgb8"
    msg.is_bigendian = 0
    msg.step = width * 3
    msg.data = pixels.tobytes()

    return msg


# --------------------------------------------------
# Convert bounding boxes to ROS detections
# --------------------------------------------------

def make_boxes(result, stamp, camera):

    msg = Detection2DArray()

    msg.header.stamp = stamp
    msg.header.frame_id = camera

    rows = result.get("data", [])

    labels = result.get("info", {}).get(
        "idToLabels", {}
    )

    seen_boxes = set()

    for row in rows:

        semantic_id = int(row["semanticId"])

        label_data = labels.get(
            str(semantic_id),
            labels.get(semantic_id, {}),
        )

        if label_data.get("class") != "cone":
            continue

        x1 = float(row["x_min"])
        y1 = float(row["y_min"])
        x2 = float(row["x_max"])
        y2 = float(row["y_max"])

        if x2 <= x1 or y2 <= y1:
            continue

        box_key = (x1, y1, x2, y2)

        if box_key in seen_boxes:
            continue

        seen_boxes.add(box_key)

        det = Detection2D()
        det.header = msg.header

        det.bbox.center.position.x = (x1 + x2) / 2
        det.bbox.center.position.y = (y1 + y2) / 2

        det.bbox.size_x = x2 - x1
        det.bbox.size_y = y2 - y1

        hypothesis = ObjectHypothesisWithPose()

        hypothesis.hypothesis.class_id = "cone"
        hypothesis.hypothesis.score = 1.0

        det.results.append(hypothesis)
        msg.detections.append(det)

    return msg


# --------------------------------------------------
# Background publishing task
# --------------------------------------------------

async def publish_synchronized():

    node = None

    render_products = {}
    rgb_annotators = {}
    bbox_annotators = {}

    image_publishers = {}
    gt_publishers = {}

    try:

        stage = omni.usd.get_context().get_stage()

        if stage is None:
            raise RuntimeError("No USD scene opened")

        # Validate cameras
        for camera_path in CAMERAS.values():

            if not stage.GetPrimAtPath(camera_path).IsValid():
                raise RuntimeError(
                    f"Camera not found: {camera_path}"
                )

        label_cones(stage)

        # Initialize ROS 2
        if not rclpy.ok():
            rclpy.init()

        node = Node(
            "synchronized_ground_truth_publisher"
        )

        # Create publishers and render products
        for name, camera_path in CAMERAS.items():

            image_publishers[name] = node.create_publisher(
                Image,
                f"{IMAGE_PREFIX}/{name}/image_raw",
                qos_profile_sensor_data,
            )

            gt_publishers[name] = node.create_publisher(
                Detection2DArray,
                f"{GT_PREFIX}/{name}",
                qos_profile_sensor_data,
            )

            render_product = rep.create.render_product(
                camera_path,
                (WIDTH, HEIGHT),
            )

            render_products[name] = render_product

            rgb = rep.AnnotatorRegistry.get_annotator(
                "rgb"
            )

            rgb_annotators[name] = rgb
            rgb.attach([render_product])

            bbox = rep.AnnotatorRegistry.get_annotator(
                "bounding_box_2d_tight"
            )

            bbox_annotators[name] = bbox
            bbox.attach([render_product])

        print("Ground-truth publisher ready")

        app = omni.kit.app.get_app()

        interval = 1.0 / PUBLISH_FPS
        last_publish = 0.0
        last_log = time.monotonic()

        frame_counts = {
            name: 0 for name in CAMERAS
        }

        # Publish continuously while playing
        while rclpy.ok():

            await app.next_update_async()

            if omni.usd.get_context().get_stage() != stage:
                break

            now = time.monotonic()

            if now - last_publish < interval:
                continue

            last_publish = now
            stamp = make_stamp()

            for camera in CAMERAS:

                rgb_data = rgb_annotators[
                    camera
                ].get_data()

                bbox_data = bbox_annotators[
                    camera
                ].get_data()

                if rgb_data is None or bbox_data is None:
                    continue

                if "data" not in bbox_data:
                    continue

                image_msg = make_image(
                    rgb_data,
                    stamp,
                    camera,
                )

                if image_msg is None:
                    continue

                gt_msg = make_boxes(
                    bbox_data,
                    stamp,
                    camera,
                )

                image_publishers[camera].publish(
                    image_msg
                )

                gt_publishers[camera].publish(
                    gt_msg
                )

                frame_counts[camera] += 1

            # Report publishing FPS every 5 seconds
            elapsed = time.monotonic() - last_log

            if elapsed >= LOG_INTERVAL:

                fps = {
                    camera: count / elapsed
                    for camera, count in frame_counts.items()
                }

                print(
                    "Published FPS | "
                    + " | ".join(
                        f"{camera}: {rate:.1f}"
                        for camera, rate in fps.items()
                    )
                    + f" | Total: {sum(fps.values()):.1f}"
                )

                for camera in frame_counts:
                    frame_counts[camera] = 0

                last_log = time.monotonic()

    except asyncio.CancelledError:

        print("Ground-truth publisher stopping")
        raise

    except Exception as exc:

        print(f"Ground-truth publisher error: {exc}")
        raise

    finally:

        # Detach annotators
        for annotators in (
            rgb_annotators,
            bbox_annotators,
        ):

            for name, annotator in annotators.items():

                try:
                    annotator.detach(
                        [render_products[name]]
                    )
                except Exception as exc:
                    print(f"Detach error: {exc}")

        # Destroy render products
        for render_product in render_products.values():

            try:
                render_product.destroy()
            except Exception as exc:
                print(f"Render cleanup error: {exc}")

        # Destroy ROS 2 node
        if node is not None:
            node.destroy_node()

        print("Ground-truth publisher stopped")


# --------------------------------------------------
# Isaac Sim behavior script
# --------------------------------------------------

class GroundTruthPublisher(BehaviorScript):

    def on_init(self):

        self.task = None
        self.playing = False
        self.destroyed = False

        print("Ground-truth behavior loaded")

    def on_play(self):

        self.playing = True
        self.start_publisher()

    def start_publisher(self):

        if self.destroyed or not self.playing:
            return

        if self.task is None or self.task.done():

            self.task = asyncio.ensure_future(
                publish_synchronized()
            )

            self.task.add_done_callback(
                self.publisher_finished
            )

    def publisher_finished(self, task):

        if task is not self.task:
            return

        self.task = None

        if task.cancelled():
            self.start_publisher()
        else:
            error = task.exception()

            if error is not None:
                print(f"Publisher failed: {error}")

    def on_pause(self):

        self.stop_publisher()

    def on_stop(self):

        self.stop_publisher()

    def on_destroy(self):

        self.destroyed = True
        self.stop_publisher()

    def stop_publisher(self):

        self.playing = False

        if self.task is not None:
            if not self.task.done():
                self.task.cancel()
    print("Ground-truth script imported successfully")

