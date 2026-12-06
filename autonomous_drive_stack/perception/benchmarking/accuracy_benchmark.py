import argparse
import time
from collections import OrderedDict

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from vision_msgs.msg import Detection2DArray


CAMERAS = ["front", "left", "right"]

PRED_PREFIX = "/detections"
GT_PREFIX = "/ground_truth"

IOU_THRESHOLD = 0.75

MIN_GT_INSTANCES = 1000
MIN_RECALL = 0.95
MAX_FDR = 0.05

MAX_CACHE = 300


def timestamp(msg):
    return (
        msg.header.stamp.sec,
        msg.header.stamp.nanosec,
    )


def get_boxes(msg):
    boxes = []

    for detection in msg.detections:
        b = detection.bbox

        x1 = b.center.position.x - b.size_x / 2
        y1 = b.center.position.y - b.size_y / 2
        x2 = b.center.position.x + b.size_x / 2
        y2 = b.center.position.y + b.size_y / 2

        if x2 > x1 and y2 > y1:
            boxes.append([x1, y1, x2, y2])

    return np.asarray(
        boxes, dtype=np.float32
    ).reshape(-1, 4)


def calculate_iou(a, b):
    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])

    intersection = (
        max(0, x2 - x1)
        * max(0, y2 - y1)
    )

    area_a = (
        max(0, a[2] - a[0])
        * max(0, a[3] - a[1])
    )

    area_b = (
        max(0, b[2] - b[0])
        * max(0, b[3] - b[1])
    )

    union = area_a + area_b - intersection

    return intersection / union if union > 0 else 0.0


def match_boxes(predictions, ground_truth):
    candidates = []

    for pi, pred in enumerate(predictions):
        for gi, gt in enumerate(ground_truth):
            iou = calculate_iou(pred, gt)

            if iou >= IOU_THRESHOLD:
                candidates.append((iou, pi, gi))

    candidates.sort(reverse=True)

    matched_predictions = set()
    matched_gt = set()
    matched_ious = []

    for iou, pi, gi in candidates:
        if pi in matched_predictions or gi in matched_gt:
            continue

        matched_predictions.add(pi)
        matched_gt.add(gi)
        matched_ious.append(iou)

    tp = len(matched_ious)
    fp = len(predictions) - tp
    fn = len(ground_truth) - tp

    return tp, fp, fn, matched_ious


class AccuracyBenchmark(Node):
    def __init__(self):
        super().__init__("accuracy_benchmark")

        self.predictions = OrderedDict()
        self.truth = OrderedDict()
        self.evaluated = set()

        self.subscriptions_list = []

        self.tp = 0
        self.fp = 0
        self.fn = 0

        self.gt_count = 0
        self.frame_count = 0

        self.iou_sum = 0.0

        self.camera_stats = {
            c: {
                "frames": 0,
                "tp": 0,
                "fp": 0,
                "fn": 0,
                "pred_received": 0,
                "gt_received": 0,
                "pred_evicted": 0,
                "gt_evicted": 0,
            }
            for c in CAMERAS
        }

        for camera in CAMERAS:
            self.subscriptions_list.append(
                self.create_subscription(
                    Detection2DArray,
                    f"{PRED_PREFIX}/{camera}",
                    lambda msg, c=camera:
                        self.on_prediction(msg, c),
                    qos_profile_sensor_data,
                )
            )

            self.subscriptions_list.append(
                self.create_subscription(
                    Detection2DArray,
                    f"{GT_PREFIX}/{camera}",
                    lambda msg, c=camera:
                        self.on_gt(msg, c),
                    qos_profile_sensor_data,
                )
            )

        print("Using live YOLO detector predictions.")
        print("Subscribed to all three cameras.")
        print("Waiting for synchronized detections...")

    def on_prediction(self, msg, camera):
        self.camera_stats[camera]["pred_received"] += 1

        key = (camera, timestamp(msg))

        if key in self.evaluated:
            return

        self.predictions[key] = get_boxes(msg)
        self.try_match(key)

        self.trim_cache(
            self.predictions,
            "pred_evicted",
        )

    def on_gt(self, msg, camera):
        self.camera_stats[camera]["gt_received"] += 1

        key = (camera, timestamp(msg))

        if key in self.evaluated:
            return

        self.truth[key] = get_boxes(msg)
        self.try_match(key)

        self.trim_cache(
            self.truth,
            "gt_evicted",
        )

    def trim_cache(self, cache, stat_name):
        while len(cache) > MAX_CACHE:
            key, _ = cache.popitem(last=False)
            camera = key[0]

            self.camera_stats[camera][stat_name] += 1

    def try_match(self, key):
        if key not in self.predictions:
            return

        if key not in self.truth:
            return

        predictions = self.predictions.pop(key)
        ground_truth = self.truth.pop(key)

        tp, fp, fn, ious = match_boxes(
            predictions,
            ground_truth,
        )

        self.evaluated.add(key)

        self.tp += tp
        self.fp += fp
        self.fn += fn

        self.gt_count += len(ground_truth)
        self.frame_count += 1

        self.iou_sum += sum(ious)

        camera = key[0]
        stats = self.camera_stats[camera]

        stats["frames"] += 1
        stats["tp"] += tp
        stats["fp"] += fp
        stats["fn"] += fn

        if self.frame_count % 30 == 0:
            print(
                f"Processed {self.frame_count} frames | "
                f"GT instances: {self.gt_count}",
                flush=True,
            )

    def report(self):
        recall = (
            self.tp / (self.tp + self.fn)
            if self.tp + self.fn
            else 0.0
        )

        fdr = (
            self.fp / (self.tp + self.fp)
            if self.tp + self.fp
            else 0.0
        )

        mean_iou = (
            self.iou_sum / self.tp
            if self.tp
            else 0.0
        )

        print("\n" + "=" * 50)
        print("LIVE YOLO CONE ACCURACY BENCHMARK")
        print("=" * 50)

        print(f"IoU threshold: {IOU_THRESHOLD}")
        print(f"Frames evaluated: {self.frame_count}")
        print(f"GT cone instances: {self.gt_count}")
        print(f"True positives: {self.tp}")
        print(f"False positives: {self.fp}")
        print(f"False negatives: {self.fn}")

        print(f"\nRecall: {recall * 100:.2f}%")
        print(f"False discovery rate: {fdr * 100:.2f}%")
        print(f"Mean matched IoU: {mean_iou:.3f}")

        print("\nPer-camera results:")

        for camera, stats in self.camera_stats.items():
            total_gt = stats["tp"] + stats["fn"]
            total_pred = stats["tp"] + stats["fp"]

            camera_recall = (
                stats["tp"] / total_gt
                if total_gt else 0.0
            )

            camera_fdr = (
                stats["fp"] / total_pred
                if total_pred else 0.0
            )

            pending_pred = sum(
                1 for key in self.predictions
                if key[0] == camera
            )

            pending_gt = sum(
                1 for key in self.truth
                if key[0] == camera
            )

            print(
                f"\n{camera}: "
                f"frames={stats['frames']}, "
                f"recall={camera_recall * 100:.2f}%, "
                f"FDR={camera_fdr * 100:.2f}%"
            )

            print(
                f"  Predictions received: "
                f"{stats['pred_received']}"
            )

            print(
                f"  Ground truth received: "
                f"{stats['gt_received']}"
            )

            print(
                f"  Unmatched predictions: "
                f"{stats['pred_evicted'] + pending_pred}"
            )

            print(
                f"  Unmatched ground truth frames: "
                f"{stats['gt_evicted'] + pending_gt}"
            )

        enough_data = (
            self.gt_count >= MIN_GT_INSTANCES
            and all(
                stats["frames"] > 0
                for stats in self.camera_stats.values()
            )
        )

        passed = (
            enough_data
            and recall >= MIN_RECALL
            and fdr <= MAX_FDR
        )

        print("\n" + "=" * 50)

        if self.frame_count == 0:
            print("INCOMPLETE: no synchronized frames.")
            print("Check perception topics and timestamps.")

        elif not enough_data:
            print(
                "INCOMPLETE: insufficient GT instances "
                "or missing camera data."
            )

        elif passed:
            print("PASS")

        else:
            print("FAIL")

        print("=" * 50)


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--seconds",
        type=float,
        default=60,
    )

    args = parser.parse_args()

    if args.seconds <= 0:
        parser.error("--seconds must be positive")

    rclpy.init()
    node = AccuracyBenchmark()

    print(
        f"Running benchmark for "
        f"{args.seconds:.0f} seconds..."
    )

    start = time.monotonic()

    try:
        while (
            rclpy.ok()
            and time.monotonic() - start < args.seconds
        ):
            rclpy.spin_once(
                node,
                timeout_sec=0.05,
            )

    except KeyboardInterrupt:
        pass

    finally:
        node.report()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()