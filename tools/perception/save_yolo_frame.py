#!/usr/bin/env python3
"""Save the latest frame from /uav/camera/detections_overlay (with depth label)."""
import os
import sys
import datetime
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from sensor_msgs.msg import Image
import numpy as np
import cv2


_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    durability=DurabilityPolicy.VOLATILE,
)


def decode(msg: Image) -> np.ndarray:
    enc = msg.encoding
    h, w = msg.height, msg.width
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc == 'bgr8':
        return buf.reshape(h, w, 3).copy()
    if enc == 'rgb8':
        return cv2.cvtColor(buf.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(buf.reshape(h, w, 4), cv2.COLOR_BGRA2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(buf.reshape(h, w, 4), cv2.COLOR_RGBA2BGR)
    if enc == 'mono8':
        return cv2.cvtColor(buf.reshape(h, w), cv2.COLOR_GRAY2BGR)
    raise ValueError(f'Unsupported encoding: {enc}')


class FrameSaver(Node):
    """Buffer the most recent frame; the caller decides when to flush it."""

    def __init__(self, topic: str):
        super().__init__('save_yolo_frame')
        self.latest = None
        self.count = 0
        self.create_subscription(Image, topic, self.cb, _QOS)
        self.get_logger().info(f'Subscribed to {topic}')

    def cb(self, msg: Image):
        try:
            self.latest = decode(msg)
            self.count += 1
        except Exception as exc:
            self.get_logger().warn(f'decode fail: {exc}')


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/uav/camera/detections_overlay'
    ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser(f'~/yolo_frame_{ts}.png')
    # 收到第一帧后再多等 settle 秒，吃到 overlay 的第二次（带 d=Xm 深度）渲染
    settle_sec = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
    timeout_sec = float(sys.argv[4]) if len(sys.argv) > 4 else 60.0

    rclpy.init()
    node = FrameSaver(topic)
    try:
        clock = node.get_clock()
        deadline = clock.now().nanoseconds + int(timeout_sec * 1e9)
        # 等首帧
        while rclpy.ok() and node.count == 0 and clock.now().nanoseconds < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.count == 0:
            node.get_logger().error('Timed out waiting for any frame.')
            sys.exit(2)
        # 再 settle 拿最新一帧
        end_settle = clock.now().nanoseconds + int(settle_sec * 1e9)
        while rclpy.ok() and clock.now().nanoseconds < end_settle:
            rclpy.spin_once(node, timeout_sec=0.1)
        img = node.latest
        if img is None:
            node.get_logger().error('No frame buffered after settle.')
            sys.exit(2)
        ok = cv2.imwrite(out, img)
        if ok:
            node.get_logger().info(
                f'Saved frame {img.shape[1]}x{img.shape[0]} (received {node.count}) -> {out}'
            )
        else:
            node.get_logger().error(f'imwrite failed: {out}')
            sys.exit(2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
