"""
webui_state_bridge.py
──────────────────────
零侵入适配器：监听现有系统 topic，转换为 WebUI 所需格式发布。

订阅（现有）:
  /uav/llm_task_status    → text_command_bridge 的状态 JSON
  /uav/emergency_stop     → Bool，WebUI E-STOP 按钮
  /uav/mode_override      → String，WebUI 模式覆盖按钮

注：/uav/llm_raw_plan、/uav/validated_plan、/uav/guardrail_log
    已由 llm_client.py 直接发布，本节点仅负责 /uav/state_machine。
"""

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool


# 状态映射：llm_task_status 的 status 字段 → WebUI 状态机阶段
_STATUS_TO_SM: dict[str, str] = {
    'READY':           'IDLE',
    'RECEIVED':        'PARSING',
    'UNKNOWN_COMMAND': 'IDLE',
    'MAPPED':          'GOING',
    'PUBLISHED':       'GOING',
    'TELEMETRY':       'GOING',
    'PLAN_START':      'PARSING',
    'PLAN_DONE':       'COMPLETED',
    'PLAN_FAILED':     'FAILSAFE',
    'ERROR':           'FAILSAFE',
    # 视觉搜索（来自 text_command_bridge _execute_find_and_goto）
    'SEARCHING':       'FINDING',
    'SEARCH_FOUND':    'GOING',       # 找到目标，开始飞向目标
    'SEARCH_FAILED':   'HOVER',       # 超时未找到，回落悬停
    'INFO':            '',            # 忽略 INFO 类消息
}

# 动作名 → 状态机阶段
_ACTION_TO_SM: dict[str, str] = {
    'TAKEOFF':        'GOING',
    'LAND':           'LANDING',
    'HOVER':          'HOVER',
    'RTL':            'RTL',
    'EMERGENCY_STOP': 'FAILSAFE',
    'GOTO_NED':       'GOING',
    'MOVE_TO':        'GOING',
    'MOVE_REL':       'GOING',
    'MOVE_VELOCITY':  'GOING',
    'RETURN_HOME':    'RTL',
    'ABORT':          'FAILSAFE',
    'FIND_AND_GOTO':  'FINDING',
    'ORBIT':          'GOING',
    'WEBUI_ESTOP':    'FAILSAFE',
    'WEBUI_HOLD':     'HOVER',
}

# 被安全层拦截的状态
_BLOCKED_STATUSES = {'UNKNOWN_COMMAND'}


class WebuiStateBridge(Node):
    def __init__(self):
        super().__init__('webui_state_bridge')

        # ── Publishers ────────────────────────────────────────────────────────
        self._sm_pub = self.create_publisher(String, '/uav/state_machine', 10)

        # ── Subscriptions ─────────────────────────────────────────────────────
        self.create_subscription(
            String, '/uav/llm_task_status', self._on_task_status, 10,
        )
        # E-STOP 信号（Bool）→ FAILSAFE
        self.create_subscription(
            Bool, '/uav/emergency_stop', self._on_estop, 10,
        )
        # 模式覆盖
        self.create_subscription(
            String, '/uav/mode_override', self._on_mode_override, 10,
        )

        self._current_state = 'IDLE'
        self._pub_state('IDLE')
        self.get_logger().info('webui_state_bridge started')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _on_task_status(self, msg: String) -> None:
        """
        text_command_bridge 发布的 llm_task_status，格式：
        {"status": "MAPPED", "command": "TAKEOFF", ...}
        """
        try:
            obj = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        status  = obj.get('status', '')
        command = obj.get('command', '')

        # 动作名优先，否则按状态字段映射
        sm_state = _ACTION_TO_SM.get(command) or _STATUS_TO_SM.get(status, '')
        if sm_state:
            self._pub_state(sm_state)

    def _on_estop(self, msg: Bool) -> None:
        if msg.data:
            self._pub_state('FAILSAFE')

    def _on_mode_override(self, msg: String) -> None:
        mode_map = {
            'HOLD':        'HOVER',
            'OFFBOARD':    'GOING',
            'MANUAL_TRIM': 'IDLE',
        }
        sm = mode_map.get(msg.data.strip().upper(), '')
        if sm:
            self._pub_state(sm)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _pub_state(self, state: str) -> None:
        if state != self._current_state:
            self._current_state = state
            self.get_logger().info(f'[SM] → {state}')
        msg = String()
        msg.data = state
        self._sm_pub.publish(msg)


def main():
    rclpy.init()
    node = WebuiStateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
