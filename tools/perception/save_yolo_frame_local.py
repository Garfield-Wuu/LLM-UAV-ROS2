#!/usr/bin/env python3
"""Capture one annotated YOLO frame by locally overlaying detections_2d on Scene."""
import os
import json
import sys
import datetime
import threading

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from sensor_msgs.msg import Image
from std_msgs.msg import String


_QOS_RGB_AIRSIM = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    durability=DurabilityPolicy.VOLATILE,
)


def ros_image_to_bgr(msg: Image) -> np.ndarray:
    enc = msg.encoding.lower()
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
    if enc in ('mono8', '8uc1'):
        return cv2.cvtColor(buf.reshape(h, w), cv2.COLOR_GRAY2BGR)
    raise ValueError(f'Unsupported encoding: {msg.encoding}')


class Saver(Node):
    def __init__(self, out_path: str):
        super().__init__('save_yolo_frame_local')
        self.out_path = out_path
        self.lock = threading.Lock()
        self.bgr = None
        self.det = None
        self.done = False

        self.create_subscription(
            Image, '/airsim_node/PX4/CameraDepth1/Scene',
            self.on_image, _QOS_RGB_AIRSIM,
        )
        self.create_subscription(
            String, '/uav/detections_2d', self.on_det, 10,
        )
        self.get_logger().info('Waiting for one Scene+detections pair...')

    def on_image(self, msg: Image):
        try:
            bgr = ros_image_to_bgr(msg)
        except Exception as e:
            self.get_logger().warn(f'decode fail: {e}')
            return
        with self.lock:
            self.bgr = bgr
        self.try_render()

    def on_det(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            self.det = payload
        self.try_render()

    def try_render(self):
        with self.lock:
            if self.done or self.bgr is None or self.det is None:
                return
            canvas = self.bgr.copy()
            payload = self.det

        dets = payload.get('detections', []) or []
        prompt = str(payload.get('prompt', ''))
        green = (0, 220, 0)
        red = (0, 0, 255)
        yellow = (0, 255, 255)
        for d in dets:
            bb = d.get('bbox') or {}
            try:
                x1, y1 = int(bb['x_min']), int(bb['y_min'])
                x2, y2 = int(bb['x_max']), int(bb['y_max'])
            except (KeyError, TypeError, ValueError):
                continue
            label = str(d.get('label', ''))
            score = float(d.get('score', 0.0))
            cv2.rectangle(canvas, (x1, y1), (x2, y2), green, 2)
            txt = f'{label} {score:.2f}'
            (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            ty = max(th + 8, y1)
            cv2.rectangle(canvas, (x1, ty - th - 6), (x1 + tw + 4, ty), green, -1)
            cv2.putText(canvas, txt, (x1 + 2, ty - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)
        if not dets and prompt:
            cv2.putText(canvas, f'{prompt} | dets=0', (8, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, red, 2, cv2.LINE_AA)
        if prompt and dets:
            cv2.putText(canvas, prompt, (8, canvas.shape[0] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, yellow, 2, cv2.LINE_AA)

        ok = cv2.imwrite(self.out_path, canvas)
        with self.lock:
            self.done = True
        if ok:
            self.get_logger().info(
                f'Saved {canvas.shape[1]}x{canvas.shape[0]} with {len(dets)} dets '
                f'-> {self.out_path}'
            )
        else:
            self.get_logger().error(f'imwrite failed: {self.out_path}')


def main():
    ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(f'~/yolo_frame_{ts}.png')
    rclpy.init()
    node = Saver(out)
    try:
        end = node.get_clock().now().nanoseconds + int(60e9)
        while rclpy.ok() and not node.done and node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.done:
            node.get_logger().error('timed out')
            sys.exit(2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
