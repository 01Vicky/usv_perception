#!/usr/bin/env python3
"""make_masks.py —— 一次抓多路原图并生成各自的蒙板模板（3 路就抓 3 份）。

链路前提：采集节点在跑，且有订阅者时才会发 `image_algo`（触发式发布）。
本脚本自己就是订阅者，所以只看采集节点是否起来。

用法（先 source 工作区）：
  # 抓三路 + 各生成一份初始蒙板（默认遮下 38%：船头/甲板）
  python3 src/usv_perception/usv_vision/scripts/make_masks.py \
      --cameras front,right,left --out-dir src/usv_perception/usv_vision/config/masks

  # 只抓模板不生成蒙板
  ... --no-mask
  # 自定义忽略区多边形（归一化 0~1，左上原点）
  ... --polygon '[[0,0.62],[1,0.62],[1,1],[0,1]]'

产出：<sensor>.png（原图模板）与 <sensor>_mask.png（黑=识别区，白=忽略区）。
生成后记得 colcon build 一次（config 是构建时拷贝），或直接放进 install share。
"""

import argparse
import os
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from usv_vision.common.qos import image_qos


class CaptureAll(Node):
    def __init__(self, sensors, topic_pattern, out_dir, timeout, want_mask, polygon):
        super().__init__("make_masks")
        self.bridge = CvBridge()
        self.sensors = sensors
        self.out_dir = out_dir
        self.want_mask = want_mask
        self.polygon = polygon
        self.done = set()
        self.frames = {}
        self.planned = list(sensors)
        for sensor in sensors:
            topic = topic_pattern.format(sensor=sensor)
            self.create_subscription(
                Image, topic, lambda msg, s=sensor: self.on_image(msg, s), image_qos()
            )
            self.get_logger().info(f"订阅 {sensor}: {topic}")
        self.create_timer(max(2.0, timeout), self.on_timeout)

    def on_image(self, msg, sensor):
        if sensor in self.done:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        self.done.add(sensor)
        self.frames[sensor] = frame
        img_path = os.path.join(self.out_dir, f"{sensor}.png")
        cv2.imwrite(img_path, frame)
        self.get_logger().info(f"{sensor}: 保存模板 {img_path} ({frame.shape[1]}x{frame.shape[0]})")
        if self.want_mask and self.polygon:
            mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            pts = np.array(
                [[int(round(x * (frame.shape[1] - 1))), int(round(y * (frame.shape[0] - 1)))]
                 for x, y in self.polygon],
                dtype=np.int32,
            )
            cv2.fillPoly(mask, [pts], 255)
            mask_path = os.path.join(self.out_dir, f"{sensor}_mask.png")
            cv2.imwrite(mask_path, mask)
            ratio = 100.0 * float((mask > 0).mean())
            self.get_logger().info(f"{sensor}: 生成蒙板 {mask_path}（忽略区 {ratio:.1f}%）")
        if len(self.done) >= len(self.planned):
            self.get_logger().info("全部完成")
            raise SystemExit(0)

    def on_timeout(self):
        missing = [s for s in self.planned if s not in self.done]
        self.get_logger().warn(f"超时，未收到: {missing}（采集节点没起或话题名不对？）")
        raise SystemExit(1 if missing else 0)


def parse_polygon(text):
    import json

    data = json.loads(text)
    return [(float(p[0]), float(p[1])) for p in data]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cameras", default="front,right,left")
    ap.add_argument("--topic-pattern", default="/sensors/camera/{sensor}/image_algo")
    ap.add_argument("--out-dir", default="src/usv_perception/usv_vision/config/masks")
    ap.add_argument("--timeout", type=float, default=15.0)
    ap.add_argument("--no-mask", dest="mask", action="store_false", default=True)
    ap.add_argument("--polygon", default="[[0,0.62],[1,0.62],[1,1],[0,1]]",
                    help="忽略区多边形（归一化 0~1），默认遮下方 38%%")
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    polygon = parse_polygon(args.polygon)
    sensors = [s.strip() for s in args.cameras.split(",") if s.strip()]

    rclpy.init()
    node = CaptureAll(sensors, args.topic_pattern, args.out_dir,
                      args.timeout, args.mask, polygon)
    try:
        rclpy.spin(node)
    except SystemExit as exc:
        code = exc.code if isinstance(exc.code, int) else 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return locals().get("code", 0)


if __name__ == "__main__":
    sys.exit(main())
