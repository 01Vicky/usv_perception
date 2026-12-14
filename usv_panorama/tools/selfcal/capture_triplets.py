#!/usr/bin/env python3
"""Capture N synchronized triplets from the three GMSL cameras.

Read-only with respect to the running stack.  ``--source pano`` (default)
subscribes to ``image_pano/compressed`` and is safe while panorama_node is
running.  ``--source raw`` subscribes to full-resolution ``image_raw`` and is
intended for the calibration-only B mode with panorama_node stopped.

The script deliberately does not start or restart cameras; if the topics are
absent or too few triplets arrive before the timeout, it exits non-zero.
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

CAMS = ["front", "left", "right"]
SOURCE_TEMPLATES = {
    "pano": "/sensors/camera/{cam}/image_pano/compressed",
    "raw": "/sensors/camera/{cam}/image_raw",
}


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, help="triplet output directory")
    ap.add_argument("--n", type=int, default=12, help="number of triplets")
    ap.add_argument("--timeout", type=float, default=60.0, help="total capture timeout")
    ap.add_argument("--skew-ms", type=float, default=30.0,
                    help="maximum front-to-other-camera stamp skew")
    ap.add_argument("--source", choices=["pano", "raw"], default="pano",
                    help="pano=1280 compressed (default), raw=1920 full resolution")
    ap.add_argument("--topic-template", default="",
                    help="ROS image topic template; empty uses source default")
    ap.add_argument("--qos-reliability", choices=["best_effort", "reliable"],
                    default="best_effort")
    args = ap.parse_args()
    if not args.topic_template:
        args.topic_template = SOURCE_TEMPLATES[args.source]
    return args


class TripletCapture(Node):
    def __init__(self, args):
        super().__init__("selfcal_triplet_capture")
        self.args = args
        self.latest = {cam: None for cam in CAMS}
        self.received = {cam: 0 for cam in CAMS}
        self.saved = 0
        self.skew_rejected = 0
        self.last_stamp = None
        self.done = False
        self.error = None
        self.meta = []

        reliability = (
            ReliabilityPolicy.BEST_EFFORT
            if args.qos_reliability == "best_effort"
            else ReliabilityPolicy.RELIABLE
        )
        qos = QoSProfile(
            depth=1,
            reliability=reliability,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.topics = {}
        msg_type = CompressedImage if args.source == "pano" else Image
        for cam in CAMS:
            topic = args.topic_template.format(cam=cam)
            self.topics[cam] = topic
            self.create_subscription(
                msg_type, topic, lambda msg, cam=cam: self.on_image(cam, msg), qos
            )
            self.get_logger().info(f"subscribed {topic} ({args.source})")

    def on_image(self, cam, msg):
        if self.done:
            return
        self.latest[cam] = msg
        self.received[cam] += 1
        if not all(v is not None for v in self.latest.values()):
            return

        stamps = {
            name: value.header.stamp.sec + value.header.stamp.nanosec * 1e-9
            for name, value in self.latest.items()
        }
        t_front = stamps["front"]
        skew = max(abs(value - t_front) for value in stamps.values())
        if skew * 1000.0 > self.args.skew_ms:
            self.skew_rejected += 1
            return

        stamp = (
            self.latest["front"].header.stamp.sec,
            self.latest["front"].header.stamp.nanosec,
        )
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        self.save(stamp, skew)

    def save(self, stamp, skew):
        idx = self.saved
        sizes = {}
        for cam in CAMS:
            msg = self.latest[cam]
            if self.args.source == "pano":
                buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
                img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                if img is None:
                    self.error = f"failed to decode compressed image for {cam}"
                    self.done = True
                    return
                height, width = img.shape[:2]
                encoding = msg.format
            else:
                width = int(msg.width)
                height = int(msg.height)
                encoding = msg.encoding.lower()
                if encoding not in ("bgr8", "rgb8"):
                    self.error = f"unsupported encoding for {cam}: {msg.encoding}"
                    self.done = True
                    return

                buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
                row = int(msg.step)
                img = buf.reshape((height, row))[:, : width * 3]
                img = img.reshape((height, width, 3))
                if encoding == "rgb8":
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

            path = os.path.join(self.args.out, f"{idx:03d}_{cam}.jpg")
            if not cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 95]):
                self.error = f"failed to write {path}"
                self.done = True
                return
            sizes[cam] = {"width": width, "height": height, "encoding": encoding}

        self.meta.append({
            "idx": idx,
            "stamp": [int(stamp[0]), int(stamp[1])],
            "skew_ms": float(skew * 1000.0),
            "size": sizes,
        })
        self.saved += 1
        self.get_logger().info(
            f"saved triplet {idx} stamp={stamp} skew={skew * 1000.0:.2f}ms"
        )
        if self.saved >= self.args.n:
            self.done = True

    def write_meta(self, complete):
        meta = {
            "source": self.args.source,
            "topics": self.topics,
            "requested": self.args.n,
            "saved": self.saved,
            "complete": bool(complete),
            "received": self.received,
            "skew_rejected": self.skew_rejected,
            "skew_max_ms": self.args.skew_ms,
            "triplets": self.meta,
            "error": self.error,
        }
        with open(os.path.join(self.args.out, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=2)
        return meta


def main():
    args = parse_args()
    if args.n <= 0:
        print("ERROR: --n must be positive", file=sys.stderr)
        return 2
    os.makedirs(args.out, exist_ok=True)

    rclpy.init()
    node = TripletCapture(args)
    started = time.monotonic()
    try:
        while rclpy.ok() and not node.done and time.monotonic() - started < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        complete = node.saved >= args.n and node.error is None
        meta = node.write_meta(complete)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if node.error:
        print(f"ERROR: {node.error}", file=sys.stderr)
        return 1
    if not complete:
        print(
            f"ERROR: captured {node.saved}/{args.n} triplet(s); "
            f"received={meta['received']}, skew_rejected={node.skew_rejected}",
            file=sys.stderr,
        )
        if all(count == 0 for count in meta["received"].values()):
            print(
                "No images received. Start the camera launch first; this tool "
                "does not start cameras automatically.",
                file=sys.stderr,
            )
        return 1
    print(f"saved {node.saved} triplet(s) to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
