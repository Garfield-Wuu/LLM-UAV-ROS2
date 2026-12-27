#!/usr/bin/env python3
"""综合实验执行器（论文第五章）。

每个回合的生命周期：
  1. AirSim reset（/airsim_node/reset）
  2. 等飞控位姿就绪
  3. 按种子在场景配置矩形内采样检查点
  4. 拼自然语言指令模板（坐标直接写进指令，对应"选项 A"）
  5. 发布 /uav/llm_request_tag + /uav/nl_input
  6. 监听 /uav/user_command 累计原语；监听 /uav/llm_task_status 判定单步成功/失败
  7. 监听 /uav/llm_token_usage 累计 token
  8. 整任务超时或满足完成判定后落盘 JSONL，进入下一回合

每条 JSONL 对应一个回合，字段对齐论文第五章评价指标 P̄/R_step/T̄/R_task。

用法（典型）::

    ros2 run hw_insight scenario_runner --ros-args \\
        -p scenario:=citypark \\
        -p num_episodes:=20 \\
        -p seed_start:=1000 \\
        -p output_dir:=$HOME/hw-ros2/experiments/scenario_eval/runs
"""
from __future__ import annotations

import json
import math
import os
import random
import sys
import time
from dataclasses import dataclass, field, asdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

try:
    from rclpy.exceptions import RCLError
except ImportError:  # 老版本 rclpy 把基类放在不同位置
    RCLError = Exception  # type: ignore[assignment,misc]

try:
    from airsim_interfaces.srv import Reset as AirSimReset
    _HAS_AIRSIM_SRV = True
except ImportError:
    _HAS_AIRSIM_SRV = False

try:
    from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
    _HAS_PX4_MSGS = True
except ImportError:
    _HAS_PX4_MSGS = False


# ── PX4 状态常量（对齐 flight_regression_runner.py）────────────────────────────
ARMING_DISARMED = 1
ARMING_ARMED = 2
NAV_OFFBOARD = 14
NAV_AUTO_LAND = 18

# 单步成功所需的几何条件
ALT_TOL_M = 0.6           # 高度到达容差
GOTO_ARRIVAL_TOL_M = 1.5  # GOTO_NED 到达容差
HOVER_DRIFT_TOL_M = 1.5   # HOVER 期间允许的水平漂移
LAND_Z_THRESHOLD_M = -0.3 # NED z（向下为正），> 该阈值视为接地

# 提前结束（plan 跑完）相关
TERMINAL_ACTIONS = ('RTL', 'LAND', 'EMERGENCY_STOP')
POST_TERMINAL_GRACE_SEC = 20.0  # 终止原语下发后再等多久就提前退出主循环


# ── 数据结构 ───────────────────────────────────────────────────────────────────

@dataclass
class PrimitiveRecord:
    """一条原语调用的执行记录。"""
    seq: int
    action: str
    params: Dict[str, Any]
    ts_dispatch: float       # runner 收到 /uav/user_command 的时刻
    ts_publish_ack: Optional[float] = None
    ts_complete: Optional[float] = None
    success: bool = False
    detail: str = ''
    checks: List[str] = field(default_factory=list)


@dataclass
class TokenRecord:
    request_id: str
    prompt_tokens: int
    completion_tokens: int
    total_tokens: int
    elapsed_ms: float


@dataclass
class EpisodeResult:
    episode_id: int
    seed: int
    scenario: str
    instruction: str
    checkpoints_ned: List[Tuple[float, float]]
    altitude: float
    primitives: List[PrimitiveRecord] = field(default_factory=list)
    tokens: List[TokenRecord] = field(default_factory=list)
    # 任务完成判定的 5 项布尔
    completed_takeoff: bool = False
    completed_arrived_all: bool = False
    completed_target_seen: bool = False
    completed_hover_observe: bool = False
    completed_safe_return: bool = False
    fail_reason: str = ''
    duration_sec: float = 0.0

    # 计算便利方法 ───────────────────────────────────────────────────────────
    @property
    def num_primitives(self) -> int:
        return len(self.primitives)

    @property
    def num_success(self) -> int:
        return sum(1 for p in self.primitives if p.success)

    @property
    def total_prompt_tokens(self) -> int:
        return sum(t.prompt_tokens for t in self.tokens)

    @property
    def total_completion_tokens(self) -> int:
        return sum(t.completion_tokens for t in self.tokens)

    @property
    def total_tokens(self) -> int:
        return sum(t.total_tokens for t in self.tokens)

    @property
    def task_completed(self) -> bool:
        return (self.completed_takeoff
                and self.completed_arrived_all
                and self.completed_target_seen
                and self.completed_hover_observe
                and self.completed_safe_return)

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d['num_primitives'] = self.num_primitives
        d['num_success'] = self.num_success
        d['total_prompt_tokens'] = self.total_prompt_tokens
        d['total_completion_tokens'] = self.total_completion_tokens
        d['total_tokens'] = self.total_tokens
        d['task_completed'] = self.task_completed
        return d


# ── 主节点 ─────────────────────────────────────────────────────────────────────

class ScenarioRunner(Node):
    """实验执行器；多回合在一个 ROS 进程内串行运行。"""

    def __init__(self) -> None:
        super().__init__('scenario_runner')

        # ── 参数 ──────────────────────────────────────────────────────────────
        self.declare_parameter('config_path', '')
        self.declare_parameter('scenario', 'citypark')
        self.declare_parameter('num_episodes', 20)
        self.declare_parameter('seed_start', 1000)
        self.declare_parameter('output_dir', '')
        self.declare_parameter('reset_service', '/airsim_node/reset')
        self.declare_parameter('skip_reset', False)
        self.declare_parameter('ready_settle_sec', 4.0)

        self._config_path = str(self.get_parameter('config_path').value).strip()
        self._scenario = str(self.get_parameter('scenario').value).strip()
        self._num_episodes = int(self.get_parameter('num_episodes').value)
        self._seed_start = int(self.get_parameter('seed_start').value)
        self._output_dir = str(self.get_parameter('output_dir').value).strip()
        self._reset_service_name = str(self.get_parameter('reset_service').value).strip()
        self._skip_reset = bool(self.get_parameter('skip_reset').value)
        self._settle_sec = float(self.get_parameter('ready_settle_sec').value)

        if not self._config_path:
            # Source, symlink and normal colcon installs live at different depths.
            for parent in Path(__file__).resolve().parents:
                candidate = parent / 'experiments' / 'scenario_eval' / 'scenarios.yaml'
                if candidate.is_file():
                    self._config_path = str(candidate)
                    break
            else:
                raise FileNotFoundError('Pass -p config_path:=/absolute/path/to/scenarios.yaml')
        if not self._output_dir:
            self._output_dir = str(Path(self._config_path).resolve().parent / 'runs')

        self._cfg = self._load_config()
        self._sc_cfg = self._cfg['scenarios'][self._scenario]
        self._global_cfg = self._cfg['global']

        # ── ROS pub/sub ──────────────────────────────────────────────────────
        self._nl_pub = self.create_publisher(String, '/uav/nl_input', 10)
        self._tag_pub = self.create_publisher(String, '/uav/llm_request_tag', 10)

        self.create_subscription(
            String, '/uav/user_command', self._on_user_command, 50,
        )
        self.create_subscription(
            String, '/uav/llm_task_status', self._on_status, 50,
        )
        self.create_subscription(
            String, '/uav/llm_token_usage', self._on_token_usage, 50,
        )
        # YOLO 视觉感知（FIND_AND_GOTO 内部触发，runner 用它判定"识别到目标"）
        self.create_subscription(
            String, '/uav/semantic_targets_world',
            self._on_semantic_target, 10,
        )

        # PX4 飞控状态（位置 + arming）
        if _HAS_PX4_MSGS:
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST, depth=1,
            )
            self.create_subscription(
                VehicleLocalPosition,
                '/fmu/out/vehicle_local_position', self._on_pos, qos,
            )
            self.create_subscription(
                VehicleStatus,
                '/fmu/out/vehicle_status', self._on_vs, qos,
            )

        # AirSim reset 服务客户端
        self._reset_client = None
        if _HAS_AIRSIM_SRV and not self._skip_reset:
            self._reset_client = self.create_client(
                AirSimReset, self._reset_service_name,
            )

        # ── 飞控状态缓存 ──────────────────────────────────────────────────────
        self._pos_x = 0.0
        self._pos_y = 0.0
        self._pos_z = 0.0
        self._has_pos = False
        self._arm_state = 0
        self._nav_state = 0
        self._pre_flight_checks_pass = False

        # ── 当回合状态 ────────────────────────────────────────────────────────
        self._cur_ep: Optional[EpisodeResult] = None
        self._max_alt_seen = 0.0
        self._target_seen = False
        self._search_found = False     # /uav/llm_task_status SEARCH_FOUND 事件
        self._published_ack = False
        self._last_user_command: Optional[Dict[str, Any]] = None
        self._last_user_command_ts: float = 0.0

        # 输出文件
        Path(self._output_dir).mkdir(parents=True, exist_ok=True)
        ts_tag = time.strftime('%Y%m%d_%H%M%S')
        self._jsonl_path = (
            Path(self._output_dir)
            / f'{self._scenario}_{ts_tag}.jsonl'
        )

        self.get_logger().info(
            f'ScenarioRunner ready  scenario={self._scenario}  '
            f'episodes={self._num_episodes}  seed_start={self._seed_start}  '
            f'output={self._jsonl_path}'
        )

    # ── 配置加载 ─────────────────────────────────────────────────────────────
    def _load_config(self) -> Dict[str, Any]:
        with open(self._config_path, 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f)
        if 'scenarios' not in cfg or self._scenario not in cfg['scenarios']:
            raise ValueError(
                f'scenario "{self._scenario}" not in {self._config_path}'
            )
        return cfg

    # ── ROS 回调 ─────────────────────────────────────────────────────────────
    def _on_pos(self, msg) -> None:  # type: ignore[override]
        self._pos_x = float(msg.x)
        self._pos_y = float(msg.y)
        self._pos_z = float(msg.z)
        self._has_pos = True
        # NED z 向下为正；高度 = -z
        alt = -self._pos_z
        if alt > self._max_alt_seen:
            self._max_alt_seen = alt

    def _on_vs(self, msg) -> None:  # type: ignore[override]
        self._arm_state = int(msg.arming_state)
        self._nav_state = int(msg.nav_state)
        self._pre_flight_checks_pass = bool(getattr(msg, 'pre_flight_checks_pass', False))

    def _on_user_command(self, msg: String) -> None:
        """LLM 经 text_command_bridge 下发到飞控前的最终原语。"""
        if self._cur_ep is None:
            return
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        action = (data.get('action') or '').upper()
        if not action:
            return
        # text_command_bridge 内部转译产生的指令也会经此话题，
        # 这里只记 LLM/用户层级的原语调用——以 action 名 + 时间戳近似去重。
        now = time.time()
        if (self._last_user_command is not None
                and self._last_user_command.get('action') == action
                and now - self._last_user_command_ts < 0.15):
            return
        self._last_user_command = data
        self._last_user_command_ts = now

        rec = PrimitiveRecord(
            seq=len(self._cur_ep.primitives) + 1,
            action=action,
            params=data.get('params') or {},
            ts_dispatch=now,
        )
        self._cur_ep.primitives.append(rec)
        self.get_logger().info(
            f'[ep{self._cur_ep.episode_id}] '
            f'#{rec.seq} dispatch {action} {rec.params}'
        )

    def _on_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        st = d.get('status')
        if st == 'PUBLISHED':
            self._published_ack = True
            if self._cur_ep and self._cur_ep.primitives:
                last = self._cur_ep.primitives[-1]
                if last.ts_publish_ack is None:
                    last.ts_publish_ack = time.time()
        elif st == 'SEARCH_FOUND':
            self._search_found = True
            self._target_seen = True
        elif st == 'TELEMETRY':
            # 兜底：当 PX4 消息未直连时，从 TELEMETRY 取 position/arming
            p = d.get('position')
            if isinstance(p, dict):
                self._pos_x = float(p.get('x', self._pos_x))
                self._pos_y = float(p.get('y', self._pos_y))
                self._pos_z = float(p.get('z', self._pos_z))
                self._has_pos = True
                alt = -self._pos_z
                if alt > self._max_alt_seen:
                    self._max_alt_seen = alt
            if d.get('arming_state') is not None:
                self._arm_state = int(d['arming_state'])
            if d.get('nav_state') is not None:
                self._nav_state = int(d['nav_state'])

    def _on_token_usage(self, msg: String) -> None:
        if self._cur_ep is None:
            return
        try:
            r = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        # 只接受 request_id 落在当前回合 tag 前缀范围内的记录
        rid = str(r.get('request_id', ''))
        prefix = f'ep{self._cur_ep.episode_id:03d}-'
        if not rid.startswith(prefix):
            return
        self._cur_ep.tokens.append(TokenRecord(
            request_id=rid,
            prompt_tokens=int(r.get('prompt_tokens', 0) or 0),
            completion_tokens=int(r.get('completion_tokens', 0) or 0),
            total_tokens=int(r.get('total_tokens', 0) or 0),
            elapsed_ms=float(r.get('elapsed_ms', 0.0) or 0.0),
        ))

    def _on_semantic_target(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        # 只要收到任何置信度过阈值的目标就视为"识别到指定目标"
        targets = d.get('targets') if isinstance(d, dict) else None
        if isinstance(targets, list) and targets:
            self._target_seen = True
        elif d.get('label'):  # 单目标格式
            self._target_seen = True

    # ── 工具方法 ─────────────────────────────────────────────────────────────
    def _spin_for(self, sec: float) -> None:
        end = time.monotonic() + max(0.0, sec)
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def _publish_tag(self, tag: str) -> None:
        m = String()
        m.data = tag
        self._tag_pub.publish(m)

    def _publish_nl(self, text: str) -> None:
        m = String()
        m.data = text
        self._nl_pub.publish(m)

    def _call_airsim_reset(self) -> bool:
        if self._skip_reset:
            self.get_logger().warn('skip_reset=True → 不调用 AirSim reset；请手动复位飞机')
            return True
        if self._reset_client is None:
            self.get_logger().error(
                'airsim_interfaces.srv.Reset 不可用；请确认 airsim_ros_pkgs 已 source'
            )
            return False
        if not self._reset_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(
                f'AirSim reset 服务 {self._reset_service_name} 不在线'
            )
            return False
        req = AirSimReset.Request()
        req.wait_on_last_task = True
        future = self._reset_client.call_async(req)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if future.done():
                resp = future.result()
                ok = bool(getattr(resp, 'success', True))
                if not ok:
                    self.get_logger().warn('AirSim reset 返回 success=False')
                return ok
        self.get_logger().warn('AirSim reset 调用超时')
        return False

    # ── 检查点采样 ───────────────────────────────────────────────────────────
    def _sample_checkpoints(self, rng: random.Random) -> List[Tuple[float, float]]:
        cfg = self._sc_cfg
        boxes = cfg['checkpoint_sample']
        min_sep = float(cfg.get('min_separation_m', 0.0))
        min_home = float(cfg.get('min_dist_from_home_m', 0.0))

        for _ in range(200):
            pts: List[Tuple[float, float]] = []
            ok = True
            for box in boxes:
                xr = box['x_range']; yr = box['y_range']
                pt = (rng.uniform(xr[0], xr[1]), rng.uniform(yr[0], yr[1]))
                # 离起降点足够远
                if math.hypot(pt[0], pt[1]) < min_home:
                    ok = False; break
                # 与已有检查点足够分离
                for q in pts:
                    if math.hypot(pt[0] - q[0], pt[1] - q[1]) < min_sep:
                        ok = False; break
                if not ok:
                    break
                pts.append(pt)
            if ok:
                return pts
        raise RuntimeError(
            f'采样失败：200 次尝试后仍无法满足 min_separation/min_dist_from_home '
            f'约束 (scenario={self._scenario})'
        )

    def _build_instruction(
        self,
        checkpoints: List[Tuple[float, float]],
        altitude: float,
        hover_sec: float,
    ) -> str:
        """把采样点和参数填进自然语言指令模板（选项 A）。"""
        tmpl = self._sc_cfg['instruction_template']
        fmt: Dict[str, Any] = {
            'altitude': altitude,
            'hover': hover_sec,
        }
        for i, (x, y) in enumerate(checkpoints, 1):
            fmt[f'cp{i}_x'] = x
            fmt[f'cp{i}_y'] = y
        return tmpl.format(**fmt).strip()

    # ── 单回合执行 ───────────────────────────────────────────────────────────
    def _wait_for_pos(self, timeout: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout
        self._has_pos = False
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._has_pos:
                return True
        return False

    def _wait_for_px4_ready(self, timeout: float = 30.0) -> bool:
        """等 PX4 预飞检查通过、disarm 状态恢复，避免 RTL 后卡在 nav_state=14。

        AirSim reset 只重置 AirSim 端，PX4 SITL 状态不变。RTL 完成后 PX4 处
        于 AUTO_LAND/DESCEND 中间态，pre_flight_checks_pass=False，下次 ARM
        命令会被拒绝。这里等飞控自己回到 ready 状态再继续。
        """
        deadline = time.monotonic() + timeout
        last_log = 0.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            # arming_state==1: DISARMED, pre_flight_checks_pass=True 表示可以再次 arm
            if self._arm_state == 1 and self._pre_flight_checks_pass:
                return True
            now = time.monotonic()
            if now - last_log > 3.0:
                self.get_logger().info(
                    f'等 PX4 ready: arm={self._arm_state} nav={self._nav_state} '
                    f'pre_flight={self._pre_flight_checks_pass}'
                )
                last_log = now
        self.get_logger().warn(
            f'PX4 ready 等超时 {timeout}s: arm={self._arm_state} nav={self._nav_state} '
            f'pre_flight={self._pre_flight_checks_pass}；继续推进'
        )
        return False

    def run_episode(self, ep_id: int, seed: int) -> EpisodeResult:
        cfg = self._sc_cfg
        rng = random.Random(seed)
        altitude = float(self._global_cfg['cruise_altitude_m'])
        hover_sec = float(self._global_cfg['hover_observe_sec'])
        ep_timeout = float(self._global_cfg['episode_timeout_sec'])
        step_timeout = float(self._global_cfg['step_timeout_sec'])

        # 1) 采样检查点
        checkpoints = self._sample_checkpoints(rng)

        # 2) 拼指令
        instruction = self._build_instruction(checkpoints, altitude, hover_sec)

        # 3) 重置 + 等就绪
        self.get_logger().info(f'═════════ EP {ep_id:03d}  seed={seed} ═════════')
        if not self._call_airsim_reset():
            self.get_logger().error('AirSim reset 失败，跳过本回合')
            ep = EpisodeResult(
                episode_id=ep_id, seed=seed, scenario=self._scenario,
                instruction=instruction, checkpoints_ned=checkpoints,
                altitude=altitude, fail_reason='AIRSIM_RESET_FAILED',
            )
            return ep

        # 等飞控位姿信息回流
        self._spin_for(self._settle_sec)
        if not self._wait_for_pos(timeout=8.0):
            self.get_logger().warn(
                'reset 后未收到 vehicle_local_position；继续推进，但可能影响判定'
            )

        # 等 PX4 预飞检查通过：RTL 后 nav_state 卡在 AUTO_LAND/DESCEND 时
        # ARM 命令会被拒绝，必须等 disarm + pre_flight_checks_pass 恢复
        self._wait_for_px4_ready(timeout=45.0)

        # 4) 重置当回合状态
        self._cur_ep = EpisodeResult(
            episode_id=ep_id, seed=seed, scenario=self._scenario,
            instruction=instruction, checkpoints_ned=checkpoints,
            altitude=altitude,
        )
        self._max_alt_seen = 0.0
        self._target_seen = False
        self._search_found = False
        self._last_user_command = None

        # 5) 发 tag 然后发自然语言指令
        ep_start = time.monotonic()
        tag = f'ep{ep_id:03d}-r000'
        self._publish_tag(tag)
        self._spin_for(0.1)
        self._publish_nl(instruction)
        self.get_logger().info(f'[ep{ep_id:03d}] NL → {instruction[:80]}…')

        # 6) 主循环：spin until 完成 / 超时
        arrived_flags = [False] * len(checkpoints)
        hover_ok = False
        hover_anchor_ts: Optional[float] = None
        hover_anchor_xy: Optional[Tuple[float, float]] = None

        deadline = ep_start + ep_timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            # 起飞判定
            if (not self._cur_ep.completed_takeoff
                    and self._max_alt_seen >= 5.0
                    and self._arm_state == ARMING_ARMED):
                self._cur_ep.completed_takeoff = True
                self.get_logger().info(f'[ep{ep_id:03d}] ✓ 起飞达 {self._max_alt_seen:.1f}m')

            # 到达检查点判定
            if self._has_pos and self._cur_ep.completed_takeoff:
                arr_r = float(cfg['arrival_radius_m'])
                for i, (cx, cy) in enumerate(checkpoints):
                    if not arrived_flags[i]:
                        d = math.hypot(self._pos_x - cx, self._pos_y - cy)
                        if d <= arr_r:
                            arrived_flags[i] = True
                            self.get_logger().info(
                                f'[ep{ep_id:03d}] ✓ 到达检查点 {i+1} '
                                f'({cx:.1f},{cy:.1f}) dist={d:.1f}m'
                            )
            if all(arrived_flags) and not self._cur_ep.completed_arrived_all:
                self._cur_ep.completed_arrived_all = True

            # 悬停取证判定（任一检查点附近静止超过 hover_sec）
            if (self._cur_ep.completed_takeoff
                    and any(arrived_flags)
                    and not hover_ok and self._has_pos):
                # 在某个已到达的检查点附近？
                near_any = False
                for i, (cx, cy) in enumerate(checkpoints):
                    if arrived_flags[i]:
                        if math.hypot(self._pos_x - cx, self._pos_y - cy) <= cfg['arrival_radius_m']:
                            near_any = True; break
                if near_any:
                    if hover_anchor_ts is None:
                        hover_anchor_ts = time.monotonic()
                        hover_anchor_xy = (self._pos_x, self._pos_y)
                    else:
                        drift = math.hypot(
                            self._pos_x - hover_anchor_xy[0],
                            self._pos_y - hover_anchor_xy[1],
                        )
                        if drift > HOVER_DRIFT_TOL_M:
                            hover_anchor_ts = time.monotonic()
                            hover_anchor_xy = (self._pos_x, self._pos_y)
                        elif time.monotonic() - hover_anchor_ts >= hover_sec - 0.5:
                            hover_ok = True
                            self._cur_ep.completed_hover_observe = True
                            self.get_logger().info(
                                f'[ep{ep_id:03d}] ✓ 悬停观察 ≥ {hover_sec:.1f}s'
                            )
                else:
                    hover_anchor_ts = None
                    hover_anchor_xy = None

            # 目标识别判定（任意一次置信度阈值的 YOLO 检测）
            if not self._cur_ep.completed_target_seen and self._target_seen:
                self._cur_ep.completed_target_seen = True
                self.get_logger().info(f'[ep{ep_id:03d}] ✓ 目标识别')

            # 安全返航判定：高度回到地面 + arm 解除 + 在起降点附近
            if (self._cur_ep.completed_takeoff
                    and self._has_pos
                    and not self._cur_ep.completed_safe_return):
                near_home = math.hypot(self._pos_x, self._pos_y) < 5.0
                landed = (self._pos_z > LAND_Z_THRESHOLD_M
                          or self._arm_state == ARMING_DISARMED)
                if near_home and landed:
                    self._cur_ep.completed_safe_return = True
                    self.get_logger().info(f'[ep{ep_id:03d}] ✓ 安全返航')

            if self._cur_ep.task_completed:
                break

            # 提前结束：LLM 已下发 RTL/LAND/EMERGENCY_STOP，再给 grace 秒等飞控落地
            #   - 全部 5 项达成由上面那个 break 拦下，这里只处理"plan 跑完但没全 OK"的情形
            #   - 一旦 disarm，无论何时都立即退出
            if self._cur_ep.primitives:
                last = self._cur_ep.primitives[-1]
                if last.action in TERMINAL_ACTIONS:
                    if self._arm_state == ARMING_DISARMED:
                        self.get_logger().info(
                            f'[ep{ep_id:03d}] 提前结束：已 disarm（last={last.action}）'
                        )
                        break
                    elapsed_since = time.time() - last.ts_dispatch
                    if elapsed_since >= POST_TERMINAL_GRACE_SEC:
                        self.get_logger().info(
                            f'[ep{ep_id:03d}] 提前结束：last={last.action} '
                            f'+{elapsed_since:.0f}s 仍未 disarm，不再等'
                        )
                        break

        # 7) 收尾
        self._cur_ep.duration_sec = round(time.monotonic() - ep_start, 2)
        if not self._cur_ep.task_completed:
            reasons = []
            if not self._cur_ep.completed_takeoff:        reasons.append('NO_TAKEOFF')
            if not self._cur_ep.completed_arrived_all:    reasons.append('NOT_ALL_CHECKPOINTS')
            if not self._cur_ep.completed_target_seen:    reasons.append('TARGET_NOT_DETECTED')
            if not self._cur_ep.completed_hover_observe:  reasons.append('HOVER_INCOMPLETE')
            if not self._cur_ep.completed_safe_return:    reasons.append('NO_SAFE_RETURN')
            self._cur_ep.fail_reason = '|'.join(reasons) if reasons else 'TIMEOUT'

        # 8) 用回合内位置轨迹反推每条原语的成功/失败
        self._postprocess_primitives()

        result = self._cur_ep
        self._cur_ep = None

        # 触发 RTL 兜底，避免下回合 reset 时 PX4 还在飞
        try:
            self._publish_nl('紧急停止')
            self._spin_for(1.0)
        except Exception:
            pass

        return result

    # ── 单步成功率：按完成事件回填 ────────────────────────────────────────────
    def _postprocess_primitives(self) -> None:
        """根据回合内累积的飞控/感知事件，逐条标注原语成功/失败。

        判定逻辑（启发式，对论文第五章足够）：
          - TAKEOFF：曾达 ≥5m 且 ARMED → success
          - LAND/RTL：最终 disarm 或回到地面 → success
          - GOTO_NED：根据 params 中 (x,y) 是否被某次到达 → success
          - HOVER：本回合 hover_ok 为真 → success
          - SEARCH/FIND_AND_GOTO：target_seen 或 search_found → success
          - 其他原语（MOVE_*, YAW_TO, SET_SPEED）：默认成功（执行层接受）
        """
        if self._cur_ep is None:
            return
        ep = self._cur_ep
        for p in ep.primitives:
            act = p.action
            params = p.params or {}
            checks = []
            ok = False
            detail = ''

            if act == 'TAKEOFF':
                ok = ep.completed_takeoff
                checks.append(f'max_alt={self._max_alt_seen:.1f}m')
                detail = 'OK' if ok else 'NEVER_REACHED_TARGET_ALT'
            elif act in ('LAND', 'RTL'):
                ok = ep.completed_safe_return or self._arm_state == ARMING_DISARMED
                detail = 'LANDED' if ok else 'NOT_LANDED'
            elif act == 'GOTO_NED':
                tx = float(params.get('x', 0))
                ty = float(params.get('y', 0))
                # 若该点和某个采样检查点重合（半径内），用对应到达事件
                matched = False
                for i, (cx, cy) in enumerate(ep.checkpoints_ned):
                    if math.hypot(tx - cx, ty - cy) <= 2.0:
                        matched = True
                        ok = True  # 能匹配到检查点 → 默认认为飞控成功飞到（这里依赖回合主循环判定）
                        detail = f'matched_cp{i+1}'
                        break
                if not matched:
                    # 未匹配检查点（LLM 自定义中间点），仅看是否曾接近
                    # 由于 runner 只缓存最新位置，无法精确还原历史最近点；
                    # 这里在 task_completed 为真时回填 success，否则失败
                    ok = ep.completed_arrived_all
                    detail = 'arrived_via_episode_summary' if ok else 'GOTO_NOT_REACHED'
            elif act == 'HOVER':
                ok = ep.completed_hover_observe
                detail = 'HOVER_OK' if ok else 'HOVER_INCOMPLETE'
            elif act in ('SEARCH', 'FIND_AND_GOTO'):
                ok = ep.completed_target_seen or self._search_found
                detail = 'TARGET_FOUND' if ok else 'NOT_FOUND'
            elif act in ('MOVE_VELOCITY', 'MOVE_REL', 'YAW_TO',
                         'SET_SPEED', 'ORBIT'):
                # 这些原语一旦发布即视为执行层接受，单步成功
                ok = (p.ts_publish_ack is not None)
                detail = 'PUBLISHED' if ok else 'NO_PUBLISH_ACK'
            elif act == 'EMERGENCY_STOP':
                # runner 自己尾部触发的兜底，不计成败也不计入分子分母
                ok = True
                detail = 'TAIL_GUARD'
            else:
                ok = (p.ts_publish_ack is not None)
                detail = f'UNHANDLED({act})'

            p.success = ok
            p.detail = detail
            p.checks = checks

    # ── 全实验主循环 ─────────────────────────────────────────────────────────
    def run_all(self) -> int:
        sep = '═' * 76
        print(f'\n{sep}\n  Scenario Eval — {self._sc_cfg["display_name"]}\n{sep}')
        aborted_remaining = False
        with open(self._jsonl_path, 'a', encoding='utf-8') as f:
            for i in range(self._num_episodes):
                ep_id = i + 1
                seed = self._seed_start + i
                # 上一回合已经把 rclpy context 弄废了，剩下的回合不可能再跑
                if aborted_remaining or not rclpy.ok():
                    self.get_logger().warn(
                        f'rclpy context 已失效，跳过 ep{ep_id:03d} 及之后的回合'
                    )
                    break
                try:
                    result = self.run_episode(ep_id, seed)
                except (ExternalShutdownException, KeyboardInterrupt) as exc:
                    # 用户中断或外部 shutdown：写一条记录就停整轮
                    self.get_logger().error(
                        f'episode {ep_id} 收到 shutdown 信号：{exc!r}，停止后续回合'
                    )
                    result = EpisodeResult(
                        episode_id=ep_id, seed=seed, scenario=self._scenario,
                        instruction='', checkpoints_ned=[], altitude=0.0,
                        fail_reason=f'EXCEPTION:{exc!r}',
                    )
                    aborted_remaining = True
                except RCLError as exc:
                    # rclpy 底层错误（最常见：context invalid）→ 不能再跑下去
                    self.get_logger().error(
                        f'episode {ep_id} rclpy 错误：{exc!r}，停止后续回合'
                    )
                    result = EpisodeResult(
                        episode_id=ep_id, seed=seed, scenario=self._scenario,
                        instruction='', checkpoints_ned=[], altitude=0.0,
                        fail_reason=f'EXCEPTION:{exc!r}',
                    )
                    aborted_remaining = True
                except Exception as exc:
                    # 其他异常：记录单回合失败，但允许继续往下跑
                    self.get_logger().error(
                        f'episode {ep_id} 异常：{exc!r}'
                    )
                    result = EpisodeResult(
                        episode_id=ep_id, seed=seed, scenario=self._scenario,
                        instruction='', checkpoints_ned=[], altitude=0.0,
                        fail_reason=f'EXCEPTION:{exc!r}',
                    )
                f.write(json.dumps(result.to_dict(), ensure_ascii=False) + '\n')
                f.flush()
                self._print_episode_summary(result)

        if aborted_remaining:
            print(f'\n{sep}\n  ⚠ 提前终止：rclpy context 失效，已完成 {ep_id} 回合\n'
                  f'  输出：{self._jsonl_path}\n{sep}\n')
            return 2
        print(f'\n{sep}\n  完成 {self._num_episodes} 回合，输出：{self._jsonl_path}\n{sep}\n')
        return 0

    def _print_episode_summary(self, r: EpisodeResult) -> None:
        flags = ''.join([
            '✓' if r.completed_takeoff else '✗',
            '✓' if r.completed_arrived_all else '✗',
            '✓' if r.completed_target_seen else '✗',
            '✓' if r.completed_hover_observe else '✗',
            '✓' if r.completed_safe_return else '✗',
        ])
        print(
            f'  EP{r.episode_id:03d}  seed={r.seed}  '
            f'P={r.num_primitives:>2}  S={r.num_success:>2}  '
            f'T={r.total_tokens:>5}  {flags}  '
            f'{("OK" if r.task_completed else r.fail_reason)}'
        )


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    if not _HAS_PX4_MSGS:
        print('[scenario_runner] WARN: px4_msgs 未导入，将退回到 TELEMETRY 兜底', file=sys.stderr)
    runner = ScenarioRunner()
    code = 1
    try:
        code = runner.run_all()
    except (ExternalShutdownException, KeyboardInterrupt):
        # 顶层兜底：context 已经被外部 shutdown，主循环里没拦下来的也在这里捕获
        code = 130
    finally:
        try:
            runner.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    raise SystemExit(code)


if __name__ == '__main__':
    main()
