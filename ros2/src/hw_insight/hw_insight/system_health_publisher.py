"""
system_health_publisher.py
──────────────────────────
每 2Hz 向 /uav/system_health 发布 JSON，聚合各节点心跳状态 + CPU/GPU 负载。
WebUI SystemHealth 面板直接订阅此 topic。

JSON 格式:
{
  "ros2_core":   {"status": "high"|"medium"|"offline"},
  "micro_xrce":  {"status": ..., "latency_ms": ...},
  "yolo_node":   {"status": ..., "fps": ...},
  "llm_backend": {"status": ..., "last_response_ms": ..., "provider": ..., "model": ...},
  "gpu_load": 0-100,
  "cpu_load": 0-100
}
"""

import json
import time
import threading
import subprocess

import psutil
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def _get_gpu_load() -> float:
    """尝试通过 nvidia-smi 获取 GPU 使用率，失败返回 -1。"""
    try:
        result = subprocess.run(
            ['nvidia-smi', '--query-gpu=utilization.gpu', '--format=csv,noheader,nounits'],
            capture_output=True, text=True, timeout=1,
        )
        if result.returncode == 0:
            return float(result.stdout.strip().split('\n')[0])
    except Exception:
        pass
    return -1.0


class SystemHealthPublisher(Node):
    def __init__(self):
        super().__init__('system_health_publisher')

        self._pub = self.create_publisher(String, '/uav/system_health', 10)

        # ── 被监控 topic 的最后收包时间 ────────────────────────────────────
        self._last_seen: dict[str, float] = {
            '/fmu/out/vehicle_status': 0.0,
            '/uav/detections': 0.0,
        }

        # 订阅各 topic 仅用于心跳记录
        for topic in self._last_seen:
            self.create_subscription(String, topic, self._make_cb(topic), 10)

        # PX4 原生 topic（px4_msgs 已 import，若未安装则跳过）
        try:
            from px4_msgs.msg import VehicleStatus
            self.create_subscription(
                VehicleStatus,
                '/fmu/out/vehicle_status',
                lambda _: self._touch('/fmu/out/vehicle_status'),
                10,
            )
        except Exception:
            pass

        # ── /uav/llm_info 订阅 — 接收 llm_client 广播的模型信息 ──────────
        self._llm_info: dict = {'provider': '—', 'model': '—', 'status': 'offline'}
        self._llm_info_age: float = 9999.0
        self._llm_info_ts: float = 0.0
        self.create_subscription(String, '/uav/llm_info', self._on_llm_info, 10)

        self.create_timer(0.5, self._publish)
        self.get_logger().info('system_health_publisher started')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _make_cb(self, topic: str):
        def cb(_msg):
            self._touch(topic)
        return cb

    def _touch(self, topic: str):
        self._last_seen[topic] = time.time()

    def _on_llm_info(self, msg: String) -> None:
        try:
            self._llm_info = json.loads(msg.data)
            self._llm_info_ts = time.time()
        except Exception:
            pass

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _age(self, topic: str) -> float:
        last = self._last_seen.get(topic, 0.0)
        return time.time() - last if last > 0 else 9999.0

    def _level(self, age: float, high: float = 1.0, medium: float = 3.0) -> str:
        if age < high:
            return 'high'
        if age < medium:
            return 'medium'
        return 'offline'

    def _publish(self):
        px4_age  = self._age('/fmu/out/vehicle_status')
        yolo_age = self._age('/uav/detections')
        llm_age  = (time.time() - self._llm_info_ts) if self._llm_info_ts > 0 else 9999.0

        cpu = psutil.cpu_percent(interval=None)
        gpu = _get_gpu_load()

        # LLM 状态：15s 内有收到 llm_info 认为在线
        llm_online = llm_age < 15.0
        llm_status = 'high' if llm_online else 'offline'

        payload = {
            'ros2_core': {
                'status': 'high',
                'latency_ms': 0,
            },
            'micro_xrce': {
                'status': self._level(px4_age, 0.5, 2.0),
                'latency_ms': int(px4_age * 1000) if px4_age < 9999 else None,
            },
            'yolo_node': {
                'status': self._level(yolo_age, 2.0, 5.0),
                'fps': round(1.0 / max(yolo_age, 0.01), 1) if yolo_age < 5 else 0.0,
            },
            'llm_backend': {
                'status': llm_status,
                'provider': self._llm_info.get('provider', '—'),
                'model': self._llm_info.get('model', '—'),
                'last_response_ms': int(llm_age * 1000) if llm_online else None,
            },
            'gpu_load': int(gpu) if gpu >= 0 else 0,
            'cpu_load': int(cpu),
        }

        msg = String()
        msg.data = json.dumps(payload)
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = SystemHealthPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
