#!/usr/bin/env python3
"""
LLMClient — Natural language → UAV flight commands via Groq / Ollama.

Data flow:
  stdin  ─────────────┐
  /uav/nl_input ──────┤──▶  build_prompt  ──▶  LLM call  ──▶  validate  ──▶  /uav/user_command
                      │
  /uav/llm_task_status ──▶  TELEMETRY state (LLM context)

Design decisions:
  - Pure stdlib HTTP (urllib.request) — zero extra Python deps, works offline for Ollama
  - ThreadPoolExecutor(max_workers=1): LLM calls run off the ROS2 spin thread, serialised
    to prevent overlapping requests
  - JSON passthrough: auto-inserted follow-up commands skip LLM entirely
  - Safety layer clamps altitude/speed and blocks unknown actions before publishing
  - Auto-TAKEOFF: if drone is GROUND and a flight action arrives, TAKEOFF is inserted first
"""

import json
import math
import os
import queue
import re
import shutil
import sys
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from hw_insight.command_compiler import compile_intent
from hw_insight.consistency_guard import guard_intent
from hw_insight.intent_schema import normalize_intent
from hw_insight.llm_intent_parser import build_intent_messages
from hw_insight.safety_validator import validate_command


# ── ANSI color / style helpers ────────────────────────────────────────────────
_RST     = '\033[0m'
_BOLD    = '\033[1m'
_DIM     = '\033[90m'
_RED     = '\033[31m'
_GREEN   = '\033[32m'
_YELLOW  = '\033[33m'
_BLUE    = '\033[34m'
_MAGENTA = '\033[35m'
_CYAN    = '\033[36m'
# readline cursor-position fix: wrap invisible escape sequences
_RL_S = '\001'
_RL_E = '\002'

_ROLE_COLORS: Dict[str, str] = {}  # filled after class definition (forward ref avoided)


def _wall_time() -> str:
    """Return current local time as HH:MM:SS — human-readable log prefix."""
    return time.strftime('%H:%M:%S')


# ── Preset model lists for interactive selection ──────────────────────────────
_GROQ_PRESETS = [
    ('llama-3.3-70b-versatile', '综合最优，推荐用于复杂任务规划'),
    ('llama-3.1-8b-instant',    '极速响应，适合简单控制指令'),
    ('mixtral-8x7b-32768',      '混合专家模型，长上下文推理'),
    ('gemma2-9b-it',            'Google Gemma2，轻量高效'),
]

_OLLAMA_PRESETS = [
    ('llama3.2',         '轻量通用模型，3B 参数'),
    ('qwen2.5:7b',       '通义千问 7B，中文优化'),
    ('qwen3-coder:30b',  '千问编程 30B，复杂规划首选'),
    ('mistral:7b',       'Mistral 7B，通用推理'),
    ('deepseek-r1:7b',   'DeepSeek-R1，推理增强'),
]

_DEFAULT_OLLAMA_HOST = os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/')
_DEFAULT_OLLAMA_MODEL = os.environ.get('OLLAMA_MODEL', 'qwen2.5-coder:7b')

# ── Allowed action set (must match COMMAND_PROTOCOL.md v2.0) ─────────────────
ALLOWED_ACTIONS = frozenset({
    'TAKEOFF', 'LAND', 'HOVER', 'MOVE_VELOCITY', 'MOVE_REL',
    'GOTO_NED', 'ORBIT', 'YAW_TO', 'RTL', 'EMERGENCY_STOP', 'SET_SPEED',
    'FIND_AND_GOTO', 'SEARCH',
})

# Safety-critical actions are never blocked by altitude/speed validation
SAFETY_PASS_ACTIONS = frozenset({'RTL', 'EMERGENCY_STOP', 'LAND', 'HOVER'})

# Telemetry freshness threshold: if no message within this many seconds, system is OFFLINE
_TELEMETRY_STALE_SEC = 3.0

# ── Task primitive alias library ──────────────────────────────────────────────
# Maps hallucinated / paraphrased action names → canonical action name.
# Keys are UPPERCASE; matching is case-insensitive in the extractor.
_ROLE_COLORS.update({
    'UAV':    _GREEN,
    'PLAN':   _CYAN,
    'SAFE':   _YELLOW,
    'THINK':  _DIM,
    'STATUS': _BLUE,
    'HELP':   _DIM,
    'LLM':    _DIM,
    'FEEDBACK': _MAGENTA,
})

_ACTION_ALIASES: Dict[str, str] = {
    # TAKEOFF variants
    'TAKE_OFF':        'TAKEOFF',
    'LIFTOFF':         'TAKEOFF',
    'LAUNCH':          'TAKEOFF',
    'ASCEND':          'TAKEOFF',
    # LAND variants
    'LANDING':         'LAND',
    'DESCEND':         'LAND',
    'SET_DOWN':        'LAND',
    # HOVER variants
    'STOP':            'HOVER',
    'WAIT':            'HOVER',
    'HOLD':            'HOVER',
    'STAY':            'HOVER',
    'PAUSE':           'HOVER',
    # MOVE_REL variants
    'MOVE':            'MOVE_REL',
    'MOVE_FORWARD':    'MOVE_REL',
    'MOVE_RELATIVE':   'MOVE_REL',
    'FLY':             'MOVE_REL',
    'FLY_RELATIVE':    'MOVE_REL',
    'GO':              'MOVE_REL',
    'TRANSLATE':       'MOVE_REL',
    # GOTO_NED variants
    'GOTO':            'GOTO_NED',
    'GO_TO':           'GOTO_NED',
    'FLY_TO':          'GOTO_NED',
    'NAVIGATE':        'GOTO_NED',
    'NAVIGATE_TO':     'GOTO_NED',
    'WAYPOINT':        'GOTO_NED',
    # MOVE_VELOCITY variants
    'VELOCITY':        'MOVE_VELOCITY',
    'SET_VELOCITY':    'MOVE_VELOCITY',
    'MOVE_VEL':        'MOVE_VELOCITY',
    # YAW_TO variants
    'ROTATE':          'YAW_TO',
    'TURN':            'YAW_TO',
    'YAW':             'YAW_TO',
    'HEADING':         'YAW_TO',
    # RTL variants
    'RETURN':          'RTL',
    'RETURN_HOME':     'RTL',
    'GO_HOME':         'RTL',
    'HOME':            'RTL',
    # EMERGENCY_STOP variants
    'EMERGENCY':       'EMERGENCY_STOP',
    'ABORT':           'EMERGENCY_STOP',
    'KILL':            'EMERGENCY_STOP',
    'E_STOP':          'EMERGENCY_STOP',
    'ESTOP':           'EMERGENCY_STOP',
    # FIND_AND_GOTO variants
    'FIND':            'FIND_AND_GOTO',
    'LOCATE':          'FIND_AND_GOTO',
    'FLY_TO_TARGET':   'FIND_AND_GOTO',
    'SEEK':            'FIND_AND_GOTO',
    'VISUAL_GOTO':     'FIND_AND_GOTO',
    'FIND_AND_FLY':    'FIND_AND_GOTO',
    'TRACK_AND_GOTO':  'FIND_AND_GOTO',
    # SEARCH variants
    'SEARCH':          'SEARCH',
    'SCAN':            'SEARCH',
    'LOOK':            'SEARCH',
    'CHECK':           'SEARCH',
    'INVESTIGATE':     'SEARCH',
}

# ── Parameter schema per action ───────────────────────────────────────────────
# Format: {param_name: (type_fn, min, max, required)}
# type_fn coerces value; min/max are None if unconstrained.
_PARAM_SCHEMA: Dict[str, list] = {
    'TAKEOFF':       [('altitude',  float, 0.5,  None, False)],
    'LAND':          [],
    'HOVER':         [('duration',  float, 0.0,  None, False)],
    'MOVE_VELOCITY': [('vx',        float, None, None, False),
                      ('vy',        float, None, None, False),
                      ('vz',        float, None, None, False),
                      ('yaw_rate',  float, None, None, False),
                      ('duration',  float, 0.0,  None, False)],
    'MOVE_REL':      [('dx',        float, None, None, False),
                      ('dy',        float, None, None, False),
                      ('dz',        float, None, None, False),
                      ('duration',  float, 0.0,  None, False)],
    'GOTO_NED':      [('x',         float, None, None, False),
                      ('y',         float, None, None, False),
                      ('altitude',  float, 0.5,  None, False)],
    'ORBIT':         [('cx',        float, None, None, False),
                      ('cy',        float, None, None, False),
                      ('radius',    float, 1.0,  None, False),
                      ('speed',     float, 0.1,  None, False),
                      ('duration',  float, 0.0,  None, False)],
    'YAW_TO':        [('angle',     float, None, None, True)],
    'RTL':           [],
    'EMERGENCY_STOP': [],
    'SET_SPEED':     [('speed',     float, 0.1,  None, True)],
    'FIND_AND_GOTO': [('query',     str,   None, None, True)],
    'SEARCH':        [('query',     str,   None, None, True)],
}

_SYSTEM_PROMPT_TEMPLATE = """You are a UAV mission planner. Convert the user's natural language instruction
into a JSON command for the autopilot. Output ONE JSON object only — no
explanation, no markdown, no <think> reasoning blocks.

Output schema:
- Single step: {{"action":"ACTION","params":{{...}}}}
- Multi step:  {{"plan":[{{"action":"ACTION","params":{{...}}}}, ...]}}
- If unsure / unsafe / params missing: {{"action":"HOVER","params":{{}}}}

ACTIONS — name(parameters)
  TAKEOFF(altitude=m,>0.5)        LAND()                     HOVER(duration=s,opt)
  MOVE_REL(dx,dy,dz=m,duration=s) MOVE_VELOCITY(vx,vy,vz=m/s, yaw_rate=rad/s, duration=s)
  GOTO_NED(x,y=m, altitude=m,>0)  ORBIT(cx,cy,radius,speed,duration)
  YAW_TO(angle=deg, absolute)     RTL()                      EMERGENCY_STOP()
  SET_SPEED(speed=m/s)            FIND_AND_GOTO(query=str)   SEARCH(query=str)

COORDINATE CONVENTIONS
  Body frame (MOVE_REL / MOVE_VELOCITY):
    dx/vx: +forward / -backward
    dy/vy: +right   / -left
    dz/vz: +down    / -up        (because NED z-axis points DOWN)
    yaw_rate: +clockwise (right turn) / -counter-clockwise
  World frame (GOTO_NED): x=north, y=east, altitude=positive_up.

SELECTION RULES
- Distance only        -> MOVE_REL.   Speed + time -> MOVE_VELOCITY.
- "turn N deg"         -> MOVE_VELOCITY with yaw_rate (NOT YAW_TO).
- "absolute heading=N" -> YAW_TO.
- Explicit x,y / NED   -> GOTO_NED.
- "fly to / approach / follow + visual target"  -> FIND_AND_GOTO (will fly).
- "is there / look / what / check / scan"       -> SEARCH (no flight).
- "return / go home / 返航 / 回家 / 回到原点 / 回起飞点" -> RTL (NEVER GOTO_NED to (0,0)).
- visual query: short label only, e.g. "person", "car", or "color,thing"
  like "red,car". Never phrases like "wearing red clothes".

PLAN COMPOSITION (multi-step) — IMPORTANT
- Compose a plan ONLY when the user asks for several actions in sequence.
- If the UAV is on GROUND and the user wants any flight/observe action,
  the plan MUST start with a TAKEOFF step at default {auto_alt} m.
- Each step runs to completion before the next; the autopilot reports
  back via telemetry, so do NOT add HOVER steps just to "wait".
- Do not insert SET_SPEED unless the user explicitly asks for a speed.

SAFETY BOUNDS
  Max altitude: {max_altitude} m   Max horizontal speed: {max_speed} m/s.
  When the user request would breach these, choose the closest safe value.

CURRENT UAV STATE
  Phase: {flight_phase}   Arming: {arming_state}
  {telemetry_block}

EXAMPLES

User: take off to 5 meters
JSON: {{"action":"TAKEOFF","params":{{"altitude":5.0}}}}

User: fly forward 10 meters
JSON: {{"action":"MOVE_REL","params":{{"dx":10,"dy":0,"dz":0,"duration":5.0}}}}

User: is there a car in front
JSON: {{"action":"SEARCH","params":{{"query":"car"}}}}

User: 起飞然后看看前面有没有违停车辆
(UAV on GROUND -> plan must begin with TAKEOFF; SEARCH=observe-only)
JSON: {{"plan":[{{"action":"TAKEOFF","params":{{"altitude":{auto_alt}}}}},{{"action":"SEARCH","params":{{"query":"car"}}}}]}}

User: take off and fly to that red car
JSON: {{"plan":[{{"action":"TAKEOFF","params":{{"altitude":{auto_alt}}}}},{{"action":"FIND_AND_GOTO","params":{{"query":"red,car"}}}}]}}

User: orbit the tower at 5 m radius for 20 seconds
JSON: {{"action":"ORBIT","params":{{"cx":0,"cy":0,"radius":5,"speed":2,"duration":20}}}}

User: 回到原点
(returning to launch / home — always RTL, never a GOTO_NED to current/(0,0))
JSON: {{"action":"RTL","params":{{}}}}

Output ONLY the JSON. No text outside JSON."""



class LLMClient(Node):
    """LLM inference node: natural language → /uav/user_command JSON."""

    def __init__(self, config_override: Optional[Dict[str, Any]] = None) -> None:
        super().__init__('llm_client')
        cfg = config_override or {}

        # ── ROS parameters ───────────────────────────────────────────────────
        self.declare_parameter('llm_provider',          'groq')
        self.declare_parameter('groq_model',            'llama-3.3-70b-versatile')
        self.declare_parameter('groq_api_key',          '')
        self.declare_parameter('ollama_model',          _DEFAULT_OLLAMA_MODEL)
        self.declare_parameter('ollama_host',           _DEFAULT_OLLAMA_HOST)
        self.declare_parameter('max_altitude_m',        30.0)
        self.declare_parameter('max_speed_ms',          3.0)
        self.declare_parameter('stdin_mode',            True)
        self.declare_parameter('verbose',               False)
        self.declare_parameter('auto_takeoff_altitude', 6.0)
        # Groq 通常数秒内返回；远程 Ollama + 大模型（如 30B）+ 长飞控 prompt 常 >20s，易误报 timed out
        self.declare_parameter('llm_timeout_sec',       120.0)
        # 避障规划模式：True 时 GOTO_NED 经 EGO-Planner 绕障导航，False 时直飞（P 控制器）
        self.declare_parameter('enable_planner',        False)
        # intent: LLM 只抽取语义槽位；action: 兼容旧的直接 action prompt。
        self.declare_parameter('parser_mode',           'intent')

        p = self.get_parameter
        self._provider     = str(p('llm_provider').value)
        self._groq_model   = str(p('groq_model').value)
        self._ollama_model = str(p('ollama_model').value)
        self._ollama_host  = str(p('ollama_host').value)
        self._max_alt      = float(p('max_altitude_m').value)
        self._max_spd      = float(p('max_speed_ms').value)
        self._stdin_mode   = bool(p('stdin_mode').value)
        self._verbose      = bool(p('verbose').value)
        self._auto_alt     = float(p('auto_takeoff_altitude').value)
        self._timeout      = float(p('llm_timeout_sec').value)
        self._enable_planner = bool(p('enable_planner').value)
        self._parser_mode  = str(p('parser_mode').value).strip().lower()

        # ── Apply interactive selection overrides (highest priority) ─────────
        # Priority: interactive selection > ROS params > environment variables
        self._provider       = cfg.get('provider',       self._provider)
        self._groq_model     = cfg.get('groq_model',     self._groq_model)
        self._ollama_model   = cfg.get('ollama_model',   self._ollama_model)
        self._ollama_host    = cfg.get('ollama_host',    self._ollama_host)
        self._enable_planner = cfg.get('enable_planner', self._enable_planner)
        self._parser_mode    = cfg.get('parser_mode',    self._parser_mode)
        if self._parser_mode not in ('intent', 'action'):
            self.get_logger().warn(
                f'未知 parser_mode={self._parser_mode!r}，已回退到 intent'
            )
            self._parser_mode = 'intent'

        # Groq API key: interactive > ROS param > env variable
        api_key_param = str(p('groq_api_key').value)
        self._groq_api_key = (
            cfg.get('groq_api_key', '')
            or api_key_param
            or os.environ.get('GROQ_API_KEY', '')
        )

        # ── State ────────────────────────────────────────────────────────────
        self._latest_telemetry: Dict[str, Any] = {}
        self._arming_state = 'UNKNOWN'
        self._flight_phase = 'UNKNOWN'
        self._is_armed     = False
        self._last_telemetry_time: Optional[float] = None  # None = never received
        self._input_q: queue.Queue = queue.Queue()
        self._llm_busy     = False
        self._executor     = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix='llm_worker',
        )

        # ── TUI state ─────────────────────────────────────────────────────────
        self._interactive      = sys.stdin.isatty()
        self._print_lock       = threading.Lock()
        # Single-round conversation gate: cleared while a round is in progress,
        # set when the round finishes; stdin_loop waits on it before next input.
        self._round_done       = threading.Event()
        self._round_done.set()
        # /stop /abort /cancel 触发：终止 _wait_move_done / _execute_plan 内的轮询，
        # 让用户随时能从一个超长任务里跳出来。每次新一轮开始时清零。
        self._abort_event      = threading.Event()
        self._last_prompt_state: str = ''  # tracks last rendered flight_phase|arm

        # ── ROS pub/sub ───────────────────────────────────────────────────────
        self._cmd_pub = self.create_publisher(String, '/uav/user_command', 10)
        self._llm_info_pub    = self.create_publisher(String, '/uav/llm_info', 10)
        # 用户面向的中文任务反馈（TTS / WebUI 可订阅）
        self._feedback_pub    = self.create_publisher(String, '/uav/llm_feedback', 10)
        # WebUI 决策链透明化
        self._webui_raw_pub   = self.create_publisher(String, '/uav/llm_raw_plan', 10)
        self._webui_guard_pub = self.create_publisher(String, '/uav/guardrail_log', 10)
        self._webui_valid_pub = self.create_publisher(String, '/uav/validated_plan', 10)
        # 实验：每次 LLM 调用后广播 token 用量与时延，供 scenario_runner 累计
        self._token_usage_pub = self.create_publisher(String, '/uav/llm_token_usage', 10)
        self.create_subscription(
            String, '/uav/llm_task_status', self._on_status, 10,
        )
        self.create_subscription(
            String, '/uav/nl_input', self._on_nl_input, 10,
        )
        # 实验：runner 在发指令前先发一个 request_tag（如 "ep03-step02"），
        # 该 tag 消费一次后清空；未提供 tag 时自动生成 "auto-{epoch_ms}"。
        self.create_subscription(
            String, '/uav/llm_request_tag', self._on_request_tag, 10,
        )
        self._pending_request_tag: Optional[str] = None
        # 每 5s 广播一次 LLM 后端信息，供 WebUI TopBar / HealthPanel 显示
        self.create_timer(5.0, self._publish_llm_info)

        # ── Cold-start warm-up flag (Ollama only) ────────────────────────────
        # Ollama 大模型首次推理（冷启动）远比后续慢，先发一条 ping 请求预热；
        # warm-up 完成前不开放用户输入，避免第一条真实指令因超时白费。
        self._warmup_done = (self._provider != 'ollama')

        # ── 10 Hz queue drainer ───────────────────────────────────────────────
        self.create_timer(0.1, self._drain_queue)

        # ── stdin reader thread + warm-up/welcome banner ─────────────────────
        if self._stdin_mode:
            # Delay stdin thread start until after warmup/welcome banner so that
            # the banner is not interleaved with the first input() prompt.
            if self._provider == 'ollama':
                # 启动后台线程做预热；预热完成后打印 banner 并启动 stdin 线程
                threading.Thread(target=self._warmup_ollama, daemon=True).start()
            else:
                self._welcome_timer = self.create_timer(0.5, self._print_welcome)
                # Groq: no warmup, start stdin immediately after banner (0.6s delay)
                threading.Thread(
                    target=self._delayed_stdin_start, daemon=True,
                ).start()
        else:
            # 非交互模式（programmatic via /uav/nl_input）：
            # ollama 也得跑预热把 _warmup_done 翻成 True，否则 _drain_queue 永远丢消息。
            if self._provider == 'ollama':
                threading.Thread(target=self._warmup_ollama, daemon=True).start()

        provider_info = (
            f'Groq / {self._groq_model}' if self._provider == 'groq'
            else f'Ollama / {self._ollama_model} @ {self._ollama_host}'
        )
        self.get_logger().info(
            f'LLMClient ready  [{provider_info}]  parser_mode={self._parser_mode}  '
            f'llm_timeout_sec={self._timeout:g}'
        )
        if self._provider == 'ollama':
            self.get_logger().info(
                f'Ollama defaults: host={_DEFAULT_OLLAMA_HOST}, '
                f'model={_DEFAULT_OLLAMA_MODEL}'
            )
        if self._provider == 'groq' and not self._groq_api_key:
            self.get_logger().warn(
                'GROQ_API_KEY 未设置！请 export GROQ_API_KEY=<key> 或'
                ' 传入 --ros-args -p groq_api_key:=<key>'
            )

    # ── TUI helpers ──────────────────────────────────────────────────────────

    def _configure_readline(self) -> None:
        try:
            import readline
            readline.set_history_length(200)
            readline.parse_and_bind('tab: complete')
        except ImportError:
            pass

    def _user_prompt_str(self) -> str:
        """Return the colorful USER prompt string (readline cursor-safe)."""
        if self._system_online():
            arm = '武装' if self._is_armed else '未解锁'
            state = f'uav[{self._flight_phase}|{arm}]'
        elif self._last_telemetry_time is None:
            state = 'uav[离线]'
        else:
            state = 'uav[离线-中断]'
        if self._interactive:
            return (
                f'{_RL_S}{_BOLD}{_CYAN}{_RL_E}'
                f'USER  {state} 请输入指令 ›'
                f'{_RL_S}{_RST}{_RL_E} '
            )
        return f'USER  {state} 请输入指令 › '

    def _redraw_prompt(self) -> None:
        """Re-draw the USER prompt line after async output may have cleared it."""
        try:
            import readline
            buf = readline.get_line_buffer()
        except Exception:
            buf = ''
        sys.stdout.write(f'\r{self._user_prompt_str()}{buf}')
        sys.stdout.flush()

    def _tui_print(self, role: str, msg: str, *, color: str = '') -> None:
        """Thread-safe timestamped role-colored print; redraws prompt if idle."""
        ts = _wall_time()
        rc = color or _ROLE_COLORS.get(role, '')
        role_fmt = f'{rc}{role:<7s}{_RST}' if rc else f'{role:<7s}'
        line = f'{_DIM}{ts}{_RST}  {role_fmt}  {msg}'
        with self._print_lock:
            sys.stdout.write(f'\r\033[K{line}\n')
            sys.stdout.flush()
            # 提示符在 stdin_loop 里始终是激活的（即便 round 进行中用户也能输
            # /stop /status 等本地命令），所以日志输出后总是 redraw。
            if self._stdin_mode and self._interactive and self._warmup_done:
                self._redraw_prompt()

    def _delayed_stdin_start(self) -> None:
        """Wait for the welcome banner to print, then start the stdin loop."""
        time.sleep(0.65)
        self._stdin_loop()

    def _print_help(self) -> None:
        ts = _wall_time()
        lines = [
            f'{_DIM}{ts}{_RST}  {_DIM}HELP   {_RST}  ─────────────────────────────────────',
            f'        自然语言指令直接输入后回车发送',
            f'        /help | /?        显示本帮助',
            f'        /status | /st     当前飞控状态摘要',
            f'        /stop | /abort    立刻悬停并打断当前任务',
            f'        /clear            清屏',
            f'        /quit | /exit     退出',
            f'        !<指令>           前缀 ! 可绕过离线安全门（如: !RTL）',
            f'        远程发送: ros2 topic pub /uav/nl_input std_msgs/msg/String ...',
            f'{_DIM}        ─────────────────────────────────────{_RST}',
        ]
        with self._print_lock:
            for l in lines:
                sys.stdout.write(f'\r\033[K{l}\n')
            sys.stdout.flush()
            if self._stdin_mode and self._interactive:
                self._redraw_prompt()

    def _print_status(self) -> None:
        ts = _wall_time()
        online = f'{_GREEN}● 在线{_RST}' if self._system_online() else f'{_RED}○ 离线{_RST}'
        arm = '武装' if self._is_armed else '未解锁'
        tele = self._latest_telemetry
        if tele:
            pos = tele.get('position') or {}
            vel = tele.get('velocity') or {}
            px = float(pos.get('x') or 0.0)
            py = float(pos.get('y') or 0.0)
            alt = round(-float(pos.get('z', 0)), 1)
            cmd = tele.get('command', 'IDLE')
            hdg = tele.get('heading_deg', 0)
            detail = (
                f'NED x={px:.2f} y={py:.2f}  高度={alt}m'
                f'  vx={vel.get("vx",0):.1f} vy={vel.get("vy",0):.1f}'
                f'  航向={hdg:.0f}°  指令={cmd}'
            )
        else:
            detail = '（尚未收到遥测）'
        msg = f'{online}  {self._flight_phase}|{arm}  {detail}'
        self._tui_print('STATUS', msg, color=_BLUE)

    # ── ROS subscriptions ─────────────────────────────────────────────────────

    def _on_status(self, msg: String) -> None:
        """Track TELEMETRY for LLM context; relay non-TELEMETRY events as feedback."""
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        status = d.get('status', '')
        if status != 'TELEMETRY':
            # Forward task-progress events to the Chinese feedback channel
            self._dispatch_event_feedback(d)
            return
        self._latest_telemetry = d
        self._last_telemetry_time = time.time()
        arm = d.get('arming_state', 0)
        self._is_armed     = (arm == 2)
        self._arming_state = 'ARMED' if self._is_armed else 'DISARMED'
        # Derive human-readable flight phase from telemetry
        # Use `or {}` to guard against explicit null values in the JSON payload
        cmd   = d.get('command', 'IDLE')
        pos   = d.get('position') or {}
        alt_m = -float(pos.get('z', 0))  # NED z → ENU alt
        if not self._is_armed or alt_m < 0.3:
            self._flight_phase = 'GROUND'
        elif cmd == 'TAKEOFF':
            self._flight_phase = 'TAKEOFF'
        elif cmd in ('LAND', 'RTL'):
            self._flight_phase = 'LANDING'
        elif cmd in ('HOVER', 'IDLE'):
            self._flight_phase = 'HOVERING'
        else:
            self._flight_phase = 'MOVING'

        # Detect TAKEOFF→HOVER transition for "起飞稳定" feedback
        prev_cmd = getattr(self, '_prev_cmd_label', None)
        if prev_cmd == 'TAKEOFF' and cmd in ('HOVER', 'IDLE'):
            self._emit_feedback(f'已起飞至 {alt_m:.1f}m 并稳定')
        self._prev_cmd_label = cmd

        # Refresh the input prompt when flight-phase / arming state changes
        new_state = f'{self._flight_phase}|{self._arming_state}'
        if new_state != self._last_prompt_state:
            self._last_prompt_state = new_state
            if self._stdin_mode and self._interactive and self._warmup_done:
                with self._print_lock:
                    self._redraw_prompt()

    # ── Chinese task feedback ────────────────────────────────────────────────

    def _emit_feedback(self, text: str) -> None:
        """Print Chinese feedback to TUI and publish on /uav/llm_feedback."""
        if not text:
            return
        # Deduplicate consecutive identical messages within 1.5s
        now = time.time()
        last = getattr(self, '_last_feedback', ('', 0.0))
        if text == last[0] and now - last[1] < 1.5:
            return
        self._last_feedback = (text, now)
        self._tui_print('FEEDBACK', text, color=_MAGENTA)
        if hasattr(self, '_feedback_pub'):
            msg = String()
            msg.data = text
            self._feedback_pub.publish(msg)

    def _dispatch_event_feedback(self, evt: Dict[str, Any]) -> None:
        """Map non-TELEMETRY status events to Chinese feedback strings."""
        status = str(evt.get('status', ''))
        # text_command_bridge.publish_status 把 extra 平铺到顶层 payload
        # （与 status/command 平级），而早期版本期望 evt['info'] 子字典。
        # 同时兼容两种结构：先取 evt['info']，缺失则用整个 evt。
        info_sub = evt.get('info')
        info: Dict[str, Any] = info_sub if isinstance(info_sub, dict) else evt
        target = str(evt.get('target') or evt.get('command') or '')

        if status == 'SEARCH_RESULT':
            # SEARCH (observe-only) primitive completed
            query = str(info.get('query', '') or '目标')
            count = int(info.get('count', 0) or 0)
            findings = info.get('findings') or []
            if count == 0:
                self._emit_feedback(f'搜索完成，未发现 {query}')
            elif count == 1 and findings:
                f0 = findings[0]
                label = f0.get('label', query)
                score = float(f0.get('score', 0.0))
                self._emit_feedback(f'已找到 1 个 {label}（置信度 {score:.2f}）')
            else:
                # Group by label
                by_label: Dict[str, int] = {}
                for f in findings:
                    lbl = str(f.get('label', query))
                    by_label[lbl] = by_label.get(lbl, 0) + 1
                summary = '、'.join(f'{n} 个 {lbl}' for lbl, n in by_label.items())
                self._emit_feedback(f'已找到 {summary}')
            return

        if status == 'SEARCH_FOUND':
            query = str(info.get('query', '') or '目标')
            label = str(info.get('label', query))
            score = float(info.get('score', 0.0))
            depth = float(info.get('depth_m', 0.0))
            self._emit_feedback(
                f'已发现目标 {label}（置信度 {score:.2f}，距离 {depth:.1f}m），正在前往'
            )
            return

        if status == 'SEARCH_FAILED':
            query = str(info.get('query', '') or '目标')
            reason = str(info.get('reason', ''))
            if reason == 'timeout':
                self._emit_feedback(f'搜索超时，未发现 {query}')
            return

        if status == 'TELEMETRY' and target == 'GOTO_NED_ARRIVED':
            x = float(info.get('x', 0.0))
            y = float(info.get('y', 0.0))
            self._emit_feedback(f'已抵达目标位置（北 {x:.1f}m，东 {y:.1f}m）')
            return

        if status == 'MAPPED':
            action = str(info.get('action', '') or target)
            if action == 'TAKEOFF':
                alt = info.get('altitude') or info.get('target_altitude_m') or self._auto_alt
                try:
                    alt = float(alt)
                except (TypeError, ValueError):
                    alt = self._auto_alt
                self._emit_feedback(f'已收到起飞指令，目标高度 {alt:.1f}m')
            elif action == 'LAND':
                self._emit_feedback('已收到降落指令')
            elif action == 'RTL':
                self._emit_feedback('已收到返航指令')
            elif action == 'EMERGENCY_STOP':
                self._emit_feedback('紧急停止已触发')
            return

    def _on_nl_input(self, msg: String) -> None:
        """Accept NL text from ROS topic (programmatic / remote control)."""
        text = msg.data.strip()
        if text:
            self._input_q.put(text)

    # ── stdin reader (daemon thread) ─────────────────────────────────────────

    def _stdin_loop(self) -> None:
        """Interactive input loop with single-round gating and local commands.

        关键设计：**不再** 在 input() 前 _round_done.wait()。提示符始终可用，
        让用户能随时打 /status / /stop / /abort 这类本地命令——尤其是飞行中
        被一条慢任务卡住时，必须能立刻打断。

        非本地输入（自然语言 / JSON）才走 round-gating：上一回合没结束就
        拒收并提示"当前任务执行中，可用 /stop 打断"。
        """
        if self._interactive:
            self._configure_readline()

        while True:
            try:
                if self._interactive:
                    line = input(self._user_prompt_str())
                else:
                    sys.stdout.write(self._user_prompt_str())
                    sys.stdout.flush()
                    raw = sys.stdin.readline()
                    if not raw:
                        break
                    line = raw
            except (EOFError, KeyboardInterrupt):
                break

            text = line.strip()
            if not text:
                continue

            # ── Local commands (always available, even mid-flight) ────────────
            low = text.lower()
            if low in ('/quit', '/exit', 'quit', 'exit'):
                rclpy.shutdown()
                break
            if low in ('/clear', '/cls'):
                sys.stdout.write('\033[2J\033[H')
                sys.stdout.flush()
                continue
            if low in ('/help', '/?', '/h'):
                self._print_help()
                continue
            if low in ('/status', '/st'):
                self._print_status()
                continue
            if low in ('/stop', '/abort', '/cancel', '/halt'):
                self._abort_current_round()
                continue

            # ── Non-local input: gate on round_done ───────────────────────────
            if not self._round_done.is_set():
                self._tui_print(
                    'BUSY',
                    '当前任务执行中，已忽略此输入。可用 /stop 打断当前任务',
                    color=_YELLOW,
                )
                continue

            # ── Gate: block until this round is done ──────────────────────────
            self._abort_event.clear()
            self._round_done.clear()
            self._input_q.put(text)

    def _abort_current_round(self) -> None:
        """User-initiated abort: stop the drone and break wait loops.

        - 立刻发 HOVER 让飞控停下（清 goto_target 等）
        - 置位 _abort_event，让 _wait_move_done / _wait_takeoff_settled /
          _execute_plan 的轮询循环立即返回
        - _round_done 由各 wait 循环的 finally 链路 set；这里不直接 set，
          避免与还在执行的 plan 线程产生竞态
        """
        if self._round_done.is_set() and not self._llm_busy:
            self._tui_print('STOP', '当前无任务，已发送 HOVER 作为安全停车',
                            color=_YELLOW)
            self._publish_cmd({'action': 'HOVER', 'params': {}})
            return
        self._tui_print('STOP', '⏹ 用户请求停止 — 正在打断当前任务并悬停',
                        color=_YELLOW)
        # 抢占式 HOVER（绕过 publish 链：不论后台 plan 在哪一步都立刻生效）
        self._publish_cmd({'action': 'HOVER', 'params': {}})
        self._emit_feedback('已收到停止指令，正在悬停')
        self._abort_event.set()

    # ── System online detection ───────────────────────────────────────────────

    def _system_online(self) -> bool:
        """True if a TELEMETRY message was received within _TELEMETRY_STALE_SEC."""
        if self._last_telemetry_time is None:
            return False
        return (time.time() - self._last_telemetry_time) < _TELEMETRY_STALE_SEC

    def _prompt(self) -> str:
        """Legacy compat: return the user prompt string."""
        return self._user_prompt_str()

    def _print_offline_warn(self, action: str = '') -> None:
        """Print a clear offline warning with recovery instructions."""
        action_hint = f'"{action}" ' if action else ''
        if self._last_telemetry_time is None:
            reason = '从未收到 PX4/AirSim 遥测数据'
        else:
            gap = time.time() - self._last_telemetry_time
            reason = f'遥测中断 {gap:.0f}s'
        self._tui_print('SAFE', f'⚠ 系统离线 — 指令 {action_hint}已被安全层拦截  原因: {reason}',
                        color=_YELLOW)
        lines = [
            '  请确认以下服务已启动:',
            '    T1  PX4 SITL        → make px4_sitl_default none_iris',
            '    T2  XRCE-DDS Agent → MicroXRCEAgent ...',
            '    T3  AirSim         → Windows 端运行',
            '    T4  ROS 主链       → ros2 launch hw_insight ...',
            '  安全动作（RTL/EMERGENCY_STOP/LAND/HOVER）可在离线时强制发送',
            '  如需绕过: 在指令前加 ! 前缀（如: !RTL）',
        ]
        with self._print_lock:
            for l in lines:
                sys.stdout.write(f'\r\033[K{_DIM}{l}{_RST}\n')
            sys.stdout.flush()

    def _print_welcome(self) -> None:
        """One-shot welcome banner printed after node finishes initialising."""
        provider_info = (
            f'Groq / {self._groq_model}' if self._provider == 'groq'
            else f'Ollama / {self._ollama_model}'
        )
        online_str = (
            f'{_GREEN}● 在线{_RST}' if self._system_online()
            else f'{_YELLOW}○ 离线（等待遥测）{_RST}'
        )
        ts = _wall_time()
        planner_str = (
            f'{_GREEN}● 避障规划启用{_RST}  (GOTO_NED → EGO-Planner)'
            if self._enable_planner
            else f'{_DIM}○ 避障规划关闭{_RST}  (GOTO_NED → 直飞)'
        )
        print(f'\n{_CYAN}{"─"*62}{_RST}')
        print(f'  {_BOLD}UAV LLM 飞控终端{_RST}  [{_CYAN}{provider_info}{_RST}]')
        print(f'  解析模式: {_BOLD}{self._parser_mode}{_RST}  (intent=小模型语义槽位解析)')
        print(f'  {_DIM}{ts}{_RST}  系统状态: {online_str}')
        print(f'  {planner_str}')
        print(f'  输入自然语言指令后按回车发送  |  Ctrl+C 退出')
        print(f'  本地命令: /help  /status  /stop  /clear  /quit  |  前缀 ! 绕过安全门')
        print(f'  远程话题: ros2 topic pub /uav/nl_input std_msgs/msg/String ...')
        print(f'{_CYAN}{"─"*62}{_RST}')
        if hasattr(self, '_welcome_timer'):
            self._welcome_timer.cancel()

    # ── Ollama cold-start warm-up ─────────────────────────────────────────────

    def _warmup_ollama(self) -> None:
        """Send a tiny ping to Ollama before opening user input.

        Ollama 大模型首次调用（冷启动）需要将权重从磁盘加载到 VRAM，
        可能需要 10–60 秒；后续调用通常在 5–10 秒内完成。
        此函数在后台线程内运行预热请求，并用动态进度条告知用户。
        """
        model_name = self._ollama_model
        host = self._ollama_host
        SPIN_CHARS = '⠋⠙⠹⠸⠼⠴⠦⠧⠇⠏'

        # ── 状态行打印 helper（覆写同一行）────────────────────────────────
        def _status(msg: str) -> None:
            print(f'\r\033[K{msg}', end='', flush=True)

        print(f'\n  正在预热 Ollama 模型 [{model_name}]，首次加载请稍候…', flush=True)

        start = __import__('time').time()
        result: dict = {}
        done_evt = threading.Event()

        def _do_request() -> None:
            try:
                payload = json.dumps({
                    'model': model_name,
                    'messages': [{'role': 'user', 'content': 'hi'}],
                    'stream': False,
                    'options': {'temperature': 0, 'num_predict': 4},
                }).encode()
                req = urllib.request.Request(
                    f'{host}/api/chat',
                    data=payload,
                    headers={'Content-Type': 'application/json'},
                    method='POST',
                )
                with urllib.request.urlopen(req, timeout=int(self._timeout)) as resp:
                    result['ok'] = json.loads(resp.read())
            except Exception as exc:  # noqa: BLE001
                result['err'] = exc
            finally:
                done_evt.set()

        req_thread = threading.Thread(target=_do_request, daemon=True)
        req_thread.start()

        # ── 动态 spinner，每 0.2s 更新一次直到请求完成 ────────────────────
        idx = 0
        while not done_evt.wait(timeout=0.2):
            elapsed = __import__('time').time() - start
            spin = SPIN_CHARS[idx % len(SPIN_CHARS)]
            _status(f'  {spin} 预热中… {elapsed:.0f}s  （首次冷启动，请稍候）')
            idx += 1

        elapsed = __import__('time').time() - start

        if 'err' in result:
            _status('')
            err = result['err']
            print(f'\n  ⚠️  预热失败（{elapsed:.1f}s）：{err}')
            print('  模型可能未加载，首条指令响应可能较慢。仍可正常使用，按 Ctrl+C 退出重试。')
        else:
            _status('')
            print(f'\n  ✅  模型已就绪！预热耗时 {elapsed:.1f}s')

        self._warmup_done = True
        self._print_welcome()
        # Start the interactive stdin loop now that warmup and banner are done
        if self._stdin_mode:
            threading.Thread(target=self._stdin_loop, daemon=True).start()

    # ── Queue drainer (10 Hz ROS timer) ──────────────────────────────────────

    def _drain_queue(self) -> None:
        """Pick up one NL input per tick; LLM calls run in background thread."""
        if not self._warmup_done:
            return  # 预热完成前不处理任何输入
        if self._llm_busy:
            return
        try:
            text = self._input_q.get_nowait()
        except queue.Empty:
            return

        # ── Force-override prefix: '!' lets experts bypass offline guard ──────
        stripped = text.lstrip()
        force_override = stripped.startswith('!')
        if force_override:
            stripped = stripped[1:].lstrip()
            text = stripped

        # ── JSON passthrough: auto-inserted follow-up commands bypass LLM ─────
        if stripped.startswith('{'):
            try:
                parsed = json.loads(stripped)
                action = str(parsed.get('action', '')).upper()
                if action in ALLOWED_ACTIONS:
                    if (not self._system_online()
                            and action not in SAFETY_PASS_ACTIONS
                            and not force_override):
                        self._print_offline_warn(action)
                        self._round_done.set()
                        return
                    self._publish_cmd(parsed)
                    self._round_done.set()
                    return
                if 'plan' in parsed:
                    if not self._system_online() and not force_override:
                        self._print_offline_warn()
                        self._round_done.set()
                        return
                    self._llm_busy = True
                    self._executor.submit(self._execute_plan_and_signal, parsed['plan'])
                    return
            except json.JSONDecodeError:
                pass

        # ── Natural-language input: offline guard (saves LLM quota) ──────────
        if not self._system_online() and not force_override:
            self._print_offline_warn()
            self._round_done.set()
            return

        # ── Deterministic flight primitives: do not spend LLM on core controls
        direct_cmd = self._parse_direct_flight_command(text)
        if direct_cmd is not None:
            if (self._flight_phase == 'GROUND'
                    and direct_cmd.get('action') in ('MOVE_REL', 'MOVE_VELOCITY', 'YAW_TO', 'ORBIT')):
                self._input_q.put(json.dumps(direct_cmd, ensure_ascii=False))
                direct_cmd = {'action': 'TAKEOFF', 'params': {'altitude': self._auto_alt}}
            self._tui_print('RULE', f'{_BOLD}{direct_cmd["action"]:<16s}{_RST} {direct_cmd["params"]}')
            # 位移指令走 plan 路径以复用 _wait_move_done 的闭环校验：
            # 发指令后阻塞到位/稳定/超时，并把"实际 vs 期望"反馈给用户。
            # 其他指令(TAKEOFF/LAND/YAW_TO/HOVER 等)保持 fire-and-forget。
            if direct_cmd.get('action') in ('MOVE_REL', 'MOVE_VELOCITY'):
                self._llm_busy = True
                self._round_done.clear()
                self._executor.submit(self._execute_plan_and_signal, [direct_cmd])
                return
            self._publish_cmd(direct_cmd)
            self._round_done.set()
            return

        # ── Show "推理中..." and hand off to background thread ───────────────
        self._tui_print('LLM', 'LLM 推理中…')
        self._llm_busy = True
        self._executor.submit(self._process_nl, text)

    def _execute_plan_and_signal(self, commands: list) -> None:
        """Wrapper: run plan then signal round done."""
        try:
            self._execute_plan(commands)
        finally:
            self._llm_busy = False
            self._round_done.set()

    # ── LLM inference pipeline ────────────────────────────────────────────────

    def _process_nl(self, text: str) -> None:
        """Runs in thread pool: call LLM, validate, then publish or execute plan."""
        llm_start = time.time()
        try:
            if self._parser_mode == 'intent':
                self._process_nl_intent(text, llm_start)
                return

            system, user = self._build_messages(text)
            if self._verbose:
                self.get_logger().info(f'[PROMPT SYS]\n{system}')
                self.get_logger().info(f'[PROMPT USR] {user}')

            raw, usage = self._call_llm(system, user)
            elapsed = time.time() - llm_start
            self._publish_token_usage(text, usage, elapsed)

            # Update "推理中" line with elapsed time
            self._tui_print('LLM', f'推理完成  {elapsed:.1f}s')

            # ── Extract and persist <think> reasoning blocks ──────────────
            raw, think = self._extract_think(raw)
            if think:
                self._log_think(text, think)

            if self._verbose:
                self.get_logger().info(f'[LLM RAW] {raw}')

            # ── WebUI: 发布原始 LLM 输出 ─────────────────────────────────
            self._publish_webui_raw(raw)

            # Try plan format first, then single command
            plan = self._extract_plan(raw)
            if plan is not None:
                self._execute_plan(plan, text)
            else:
                cmd = self._parse_and_validate(raw)
                if cmd:
                    cmd = self._apply_relative_language_overrides(text, cmd)
                    self._publish_cmd(cmd)
                else:
                    self._tui_print('LLM', f'响应解析失败: {raw[:100]}', color=_RED)

        except urllib.error.HTTPError as exc:
            body = exc.read().decode(errors='replace')
            self._tui_print('LLM', f'HTTP {exc.code}: {body[:120]}', color=_RED)
            self.get_logger().error(f'LLM HTTP {exc.code}: {body[:200]}')
        except Exception as exc:
            self._tui_print('LLM', f'错误: {exc}', color=_RED)
            self.get_logger().error(f'LLM call failed: {exc}')
        finally:
            self._llm_busy = False
            self._round_done.set()

    def _process_nl_intent(self, text: str, llm_start: float) -> None:
        """LLM path for small models: intent slots -> compiler -> validator."""
        system, user = build_intent_messages(text, self._telemetry_context_line())
        if self._verbose:
            self.get_logger().info(f'[INTENT PROMPT SYS]\n{system}')
            self.get_logger().info(f'[INTENT PROMPT USR] {user}')

        raw, usage = self._call_llm(system, user)
        elapsed = time.time() - llm_start
        self._publish_token_usage(text, usage, elapsed)
        self._tui_print('LLM', f'意图解析完成  {elapsed:.1f}s')

        raw, think = self._extract_think(raw)
        if think:
            self._log_think(text, think)
        if self._verbose:
            self.get_logger().info(f'[INTENT RAW] {raw}')

        # ── WebUI: 发布意图原始输出 ───────────────────────────────────────
        self._publish_webui_raw(raw)

        obj = self._extract_json_robust(raw)
        if obj is None:
            self._tui_print('LLM', f'意图 JSON 解析失败: {raw[:100]}', color=_RED)
            self._publish_cmd({'action': 'HOVER', 'params': {}})
            return

        intent = normalize_intent(obj)
        guarded, guard_reasons = guard_intent(text, intent)
        for reason in guard_reasons:
            self.get_logger().warn(f'[INTENT GUARD] {reason}')
            self._publish_webui_guardrail(reason)  # WebUI: 每条拦截原因发布

        cmd, compile_reason = compile_intent(guarded, self._auto_alt)
        cmd, safety_warnings = validate_command(
            cmd,
            max_altitude_m=self._max_alt,
            max_speed_ms=self._max_spd,
        )
        for warning in safety_warnings:
            self.get_logger().warn(f'[INTENT SAFETY] {warning}')

        queued_cmd = cmd
        cmd, auto_inserted = self._maybe_auto_takeoff(cmd)
        intent_label = guarded.get('intent', 'unknown')
        self._tui_print(
            'INTENT',
            f'{intent_label} → {_BOLD}{cmd.get("action", "?"):<16s}{_RST} '
            f'{cmd.get("params", {})}  ({compile_reason})',
        )
        if auto_inserted:
            self.get_logger().info(
                f'[INTENT] Grounded: queued compiled command after TAKEOFF: {queued_cmd}'
            )
        self._publish_cmd(cmd)

    def _build_messages(self, user_text: str) -> Tuple[str, str]:
        """Construct system prompt with current TELEMETRY context."""
        tele = self._latest_telemetry
        if tele:
            pos = tele.get('position') or {}
            vel = tele.get('velocity') or {}
            alt_m = round(-float(pos.get('z', 0)), 1)
            tele_block = (
                f'alt={alt_m}m '
                f'x={float(pos.get("x") or 0):.1f} y={float(pos.get("y") or 0):.1f} '
                f'hdg={float(tele.get("heading_deg") or 0):.0f}deg '
                f'cmd={tele.get("command", "IDLE")}'
            )
        else:
            tele_block = 'no telemetry'

        system = _SYSTEM_PROMPT_TEMPLATE.format(
            max_altitude=self._max_alt,
            max_speed=self._max_spd,
            auto_alt=self._auto_alt,
            arming_state=self._arming_state,
            flight_phase=self._flight_phase,
            telemetry_block=tele_block,
        )
        return system, user_text

    def _telemetry_context_line(self) -> str:
        """Compact telemetry context for the intent parser prompt."""
        tele = self._latest_telemetry
        if not tele:
            return 'telemetry unavailable'
        pos = tele.get('position') or {}
        heading = float(tele.get('heading_deg') or 0.0)
        alt_m = -float(pos.get('z', 0.0))
        return (
            f'phase={self._flight_phase}, armed={self._arming_state}, '
            f'altitude_m={alt_m:.1f}, heading_deg={heading:.0f}, '
            f'command={tele.get("command", "IDLE")}'
        )

    def _maybe_auto_takeoff(self, cmd: Dict[str, Any]) -> Tuple[Dict[str, Any], bool]:
        """Queue movement after TAKEOFF when the aircraft is still on ground."""
        action = str(cmd.get('action', '')).upper()
        if (
            self._flight_phase == 'GROUND'
            and action not in ('TAKEOFF', 'HOVER', 'LAND', 'RTL', 'EMERGENCY_STOP')
        ):
            self._input_q.put(json.dumps(cmd, ensure_ascii=False))
            return {'action': 'TAKEOFF', 'params': {'altitude': self._auto_alt}}, True
        return cmd, False

    # ── LLM provider calls ────────────────────────────────────────────────────

    def _call_llm(self, system: str, user: str) -> Tuple[str, Dict[str, Any]]:
        """Returns (raw_text, usage_dict).

        usage_dict keys: provider, model, prompt_tokens, completion_tokens,
        total_tokens.  Missing fields are set to 0 so downstream summation is
        safe when an upstream API does not return token counts.
        """
        if self._provider == 'groq':
            return self._call_groq(system, user)
        return self._call_ollama(system, user)

    def _call_groq(self, system: str, user: str) -> Tuple[str, Dict[str, Any]]:
        if not self._groq_api_key:
            raise RuntimeError(
                'GROQ_API_KEY 未设置。请 export GROQ_API_KEY=<key> 或'
                ' --ros-args -p groq_api_key:=<key>'
            )
        payload = json.dumps({
            'model': self._groq_model,
            'messages': [
                {'role': 'system', 'content': system},
                {'role': 'user',   'content': user},
            ],
            'max_tokens': 500,
            'temperature': 0.1,
            # Force pure JSON output — eliminates hallucinated explanation text.
            # Requires the word "json" to appear in the system prompt (satisfied above).
            'response_format': {'type': 'json_object'},
        }).encode()
        req = urllib.request.Request(
            'https://api.groq.com/openai/v1/chat/completions',
            data=payload,
            headers={
                'Authorization': f'Bearer {self._groq_api_key}',
                'Content-Type':  'application/json',
                'User-Agent':    'curl/7.81.0',
            },
            method='POST',
        )
        with urllib.request.urlopen(req, timeout=int(self._timeout)) as resp:
            body = json.loads(resp.read())
        text = body['choices'][0]['message']['content'].strip()
        usage = body.get('usage') or {}
        usage_dict = {
            'provider': 'groq',
            'model': self._groq_model,
            'prompt_tokens': int(usage.get('prompt_tokens', 0) or 0),
            'completion_tokens': int(usage.get('completion_tokens', 0) or 0),
            'total_tokens': int(usage.get('total_tokens', 0) or 0),
        }
        if usage_dict['total_tokens'] == 0:
            usage_dict['total_tokens'] = (
                usage_dict['prompt_tokens'] + usage_dict['completion_tokens']
            )
        return text, usage_dict

    def _call_ollama(self, system: str, user: str) -> Tuple[str, Dict[str, Any]]:
        payload = json.dumps({
            'model': self._ollama_model,
            'messages': [
                {'role': 'system', 'content': system},
                {'role': 'user',   'content': user},
            ],
            'stream': False,
            # format:"json" forces pure JSON output on models that support it.
            # Models with <think> reasoning blocks (e.g. DeepSeek-R1) may wrap
            # JSON in reasoning; _extract_json_robust strips <think> blocks.
            'format': 'json',
            'options': {'temperature': 0.0, 'top_p': 0.8},
        }).encode()
        req = urllib.request.Request(
            f'{self._ollama_host}/api/chat',
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urllib.request.urlopen(req, timeout=int(self._timeout)) as resp:
            body = json.loads(resp.read())
        text = body['message']['content'].strip()
        # Ollama /api/chat returns prompt_eval_count + eval_count at top level.
        prompt_t = int(body.get('prompt_eval_count', 0) or 0)
        completion_t = int(body.get('eval_count', 0) or 0)
        usage_dict = {
            'provider': 'ollama',
            'model': self._ollama_model,
            'prompt_tokens': prompt_t,
            'completion_tokens': completion_t,
            'total_tokens': prompt_t + completion_t,
        }
        return text, usage_dict

    # ── Robust JSON extraction ────────────────────────────────────────────────

    @staticmethod
    def _balanced_json_candidates(text: str) -> list:
        """Extract all top-level balanced {...} substrings from text.

        Returns candidates in order of appearance; longest first within ties.
        Handles nested braces correctly.
        """
        candidates = []
        depth = 0
        start = -1
        for i, ch in enumerate(text):
            if ch == '{':
                if depth == 0:
                    start = i
                depth += 1
            elif ch == '}':
                depth -= 1
                if depth == 0 and start != -1:
                    candidates.append(text[start:i + 1])
                    start = -1
        # Sort: longer candidates first (usually contain more context)
        candidates.sort(key=len, reverse=True)
        return candidates

    @staticmethod
    def _strip_fences(text: str) -> str:
        """Remove markdown code fences and <think> blocks; return clean text."""
        import re as _re
        text = _re.sub(r'```(?:json)?\s*', '', text)
        # <think> blocks are logged separately by _extract_think; strip any remainder
        text = _re.sub(r'<think>.*?</think>', '', text, flags=_re.DOTALL)
        return text.strip()

    @staticmethod
    def _extract_think(raw: str) -> Tuple[str, str]:
        """Separate <think>...</think> reasoning blocks from the LLM response.

        Returns:
            (text_without_think, joined_think_content)
        think_content is an empty string when no blocks are present.
        """
        import re
        blocks = re.findall(r'<think>(.*?)</think>', raw, flags=re.DOTALL)
        think = '\n\n'.join(b.strip() for b in blocks if b.strip())
        cleaned = re.sub(r'<think>.*?</think>', '', raw, flags=re.DOTALL).strip()
        return cleaned, think

    def _log_think(self, user_text: str, think: str) -> None:
        """Persist <think> reasoning to ROS2 logger and print a summary to terminal.

        Full reasoning is written to the ROS2 log file (~/.ros/log/...) for
        post-hoc inspection.  The terminal only shows a one-line digest so as
        not to interrupt the conversational flow.
        """
        if not think:
            return

        lines      = [l for l in think.splitlines() if l.strip()]
        char_count = len(think)
        line_count = len(lines)

        # ── Terminal: show up to 3 lines of reasoning ─────────────────────────
        if self._stdin_mode:
            header = f'模型思考摘录（{char_count}字/{line_count}行）'
            self._tui_print('THINK', header)
            for l in lines[:3]:
                preview = l[:100] + ('…' if len(l) > 100 else '')
                self._tui_print('THINK', f'  {preview}')
            if line_count > 3:
                self._tui_print('THINK', f'  … 共{line_count}行，完整内容见 ROS 日志')

        # ── ROS2 logger: full content (persisted to ~/.ros/log/) ─────────────
        sep = '─' * 56
        self.get_logger().info(
            f'[THINK] 指令="{user_text}"  ({char_count}字)\n'
            f'{sep}\n'
            f'{think}\n'
            f'{sep}'
        )

    @staticmethod
    def _normalize_action(raw_action: str) -> str:
        """Resolve alias → canonical action name. Returns UPPERCASE canonical or raw."""
        upper = raw_action.strip().upper()
        return _ACTION_ALIASES.get(upper, upper)

    @staticmethod
    def _coerce_params(action: str, params: Dict[str, Any]) -> Dict[str, Any]:
        """Apply schema-driven type coercion and range clamping to params dict.

        Unknown params are passed through unchanged.
        """
        schema = _PARAM_SCHEMA.get(action, [])
        out = dict(params)
        for name, type_fn, lo, hi, _ in schema:
            if name in out:
                try:
                    v = type_fn(out[name])
                    if lo is not None:
                        v = max(lo, v)
                    if hi is not None:
                        v = min(hi, v)
                    out[name] = v
                except (ValueError, TypeError):
                    pass  # keep original; validation layer will catch it
        return out

    def _extract_json_robust(self, raw: str) -> Optional[Dict[str, Any]]:
        """Multi-strategy JSON extractor from LLM response.

        Strategy order (stops at first success):
          S1 — Direct parse after fence/think-block stripping
          S2 — Try each balanced {...} candidate (longest first)
          S3 — Regex for bare "action" / "plan" key patterns
        """
        import re

        text = self._strip_fences(raw)

        # S1: direct parse
        try:
            return json.loads(text)
        except json.JSONDecodeError:
            pass

        # S2: balanced brace candidates
        for cand in self._balanced_json_candidates(text):
            try:
                obj = json.loads(cand)
                if isinstance(obj, dict):
                    # Accept if it looks like a UAV command, plan, or intent.
                    if 'action' in obj or 'plan' in obj or 'intent' in obj:
                        return obj
            except json.JSONDecodeError:
                continue

        # S3: regex fallback — look for {"action":"...", ...} or {"plan":[...]}
        patterns = [
            r'\{[^{}]*"action"\s*:\s*"[^"]+?"[^{}]*\}',          # single cmd
            r'\{[^{}]*"intent"\s*:\s*"[^"]+?"[^{}]*\}',          # single intent
            r'\{\s*"plan"\s*:\s*\[[\s\S]*?\]\s*\}',               # plan block
        ]
        for pat in patterns:
            m = re.search(pat, text, re.DOTALL)
            if m:
                try:
                    obj = json.loads(m.group())
                    if isinstance(obj, dict):
                        return obj
                except json.JSONDecodeError:
                    continue

        return None

    # ── Safety validation ─────────────────────────────────────────────────────

    def _extract_plan(self, raw: str) -> Optional[list]:
        """Return list of commands if LLM responded with plan format, else None."""
        obj = self._extract_json_robust(raw)
        if obj is None:
            return None
        if 'plan' in obj and isinstance(obj['plan'], list):
            return obj['plan']
        return None

    def _parse_and_validate_single(self, cmd: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """Validate a single command dict (already parsed). Used by _execute_plan."""
        raw_action = str(cmd.get('action', ''))
        action = self._normalize_action(raw_action)
        if action not in ALLOWED_ACTIONS:
            self.get_logger().warn(f'plan 步骤包含未知 action "{raw_action}"，跳过')
            return None
        params: Dict[str, Any] = self._coerce_params(action, dict(cmd.get('params', {})))
        if action in SAFETY_PASS_ACTIONS:
            return {'action': action, 'params': params}
        # Visual search: no altitude/speed params to clamp; pass through directly
        if action == 'FIND_AND_GOTO':
            return {'action': action, 'params': params}
        if 'altitude' in params:
            alt = float(params['altitude'])
            if alt > self._max_alt:
                params['altitude'] = self._max_alt
        for k in ('vx', 'vy', 'speed'):
            if k in params:
                v = float(params[k])
                if abs(v) > self._max_spd:
                    params[k] = math.copysign(self._max_spd, v)
        return {'action': action, 'params': params}

    def _parse_and_validate(self, raw: str) -> Optional[Dict[str, Any]]:
        """Extract JSON from LLM response and apply safety guardrails."""
        obj = self._extract_json_robust(raw)
        if obj is None:
            return None

        raw_action = str(obj.get('action', '')).strip()
        action = self._normalize_action(raw_action)

        if action not in ALLOWED_ACTIONS:
            self.get_logger().warn(
                f'LLM 输出未知 action "{raw_action}"'
                + (f' (别名候选: {action})' if action != raw_action else '')
                + '，回退到 HOVER'
            )
            return {'action': 'HOVER', 'params': {}}

        params: Dict[str, Any] = self._coerce_params(
            action, dict(obj.get('params', {}))
        )

        # Safety-critical actions bypass all parameter checks
        if action in SAFETY_PASS_ACTIONS:
            return {'action': action, 'params': params}

        # Visual-semantic actions: pass through with minimal validation (no speed/altitude params)
        if action == 'FIND_AND_GOTO':
            query = str(params.get('query', '')).strip()
            if not query:
                self.get_logger().warn('FIND_AND_GOTO: empty query, falling back to HOVER')
                return {'action': 'HOVER', 'params': {}}
            return {'action': action, 'params': {'query': query}}

        # Clamp altitude
        if 'altitude' in params:
            alt = float(params['altitude'])
            if alt > self._max_alt:
                self.get_logger().warn(
                    f'高度请求 {alt}m 超限 {self._max_alt}m，已截断'
                )
                params['altitude'] = self._max_alt

        # Clamp horizontal speeds and orbit speed
        for k in ('vx', 'vy', 'speed'):
            if k in params:
                v = float(params[k])
                if abs(v) > self._max_spd:
                    clamped = math.copysign(self._max_spd, v)
                    self.get_logger().warn(f'{k}={v} 超限，已截断至 {clamped}')
                    params[k] = clamped

        # Auto-TAKEOFF: inject TAKEOFF before any flight action when grounded
        if self._flight_phase == 'GROUND' and action != 'TAKEOFF':
            self.get_logger().info(
                f'无人机在地面，自动插入 TAKEOFF 后续执行 {action}'
            )
            self._input_q.put(json.dumps({'action': action, 'params': params}))
            return {'action': 'TAKEOFF', 'params': {'altitude': self._auto_alt}}

        return {'action': action, 'params': params}

    @staticmethod
    def _relative_turn_direction(user_text: str) -> int:
        text = ''.join(user_text.lower().split())
        right_terms = ('右转', '向右转', '往右转', '顺时针', '右旋')
        left_terms = ('左转', '向左转', '往左转', '逆时针', '左旋')
        wants_right = any(term in text for term in right_terms)
        wants_left = any(term in text for term in left_terms)
        if wants_right and not wants_left:
            return 1
        if wants_left and not wants_right:
            return -1
        return 0

    @staticmethod
    def _chinese_number_to_float(token: str) -> Optional[float]:
        digits = {'零': 0, '一': 1, '二': 2, '两': 2, '三': 3, '四': 4,
                  '五': 5, '六': 6, '七': 7, '八': 8, '九': 9}
        if not token:
            return None
        if '点' in token:
            left, right = token.split('点', 1)
            base = LLMClient._chinese_number_to_float(left) or 0.0
            frac = ''.join(str(digits[c]) for c in right if c in digits)
            return base + (float(f'0.{frac}') if frac else 0.0)
        if token == '十':
            return 10.0
        if '十' in token:
            left, right = token.split('十', 1)
            tens = digits.get(left, 1) if left else 1
            ones = digits.get(right, 0) if right else 0
            return float(tens * 10 + ones)
        if token in digits:
            return float(digits[token])
        return None

    @staticmethod
    def _extract_quantity(text: str, units: Tuple[str, ...]) -> Optional[float]:
        unit_pattern = '|'.join(re.escape(unit) for unit in units)
        numeric = re.search(rf'(\d+(?:\.\d+)?)\s*(?:{unit_pattern})', text)
        if numeric:
            return float(numeric.group(1))
        chinese = re.search(rf'([零一二两三四五六七八九十点]+)\s*(?:{unit_pattern})', text)
        if chinese:
            return LLMClient._chinese_number_to_float(chinese.group(1))
        return None

    @staticmethod
    def _has_any(text: str, terms: Tuple[str, ...]) -> bool:
        return any(term in text for term in terms)

    def _parse_direct_flight_command(self, user_text: str) -> Optional[Dict[str, Any]]:
        """Deterministically parse common low-level flight primitives.

        These commands are safety-critical and have stable semantics, so they
        should not depend on LLM interpretation or prompt examples.

        Multi-step instructions (containing "然后/接着/再/and then" etc.) are
        delegated to the LLM so the rule layer never silently drops steps.
        """
        # ── Multi-step gate: defer composite instructions to the LLM ──────────
        # Strict markers: presence guarantees a multi-step intent.
        strong_markers = (
            '然后', '接着', '之后', '同时', '并且',
            '依次', '逐个', '逐一',
            '完成后', '完毕后', '完成之后', '到达后',
            '检查点', '航点', 'waypoint', 'checkpoint',
            'then', 'after that', 'and then',
        )
        # Weak markers: only count when they appear *between* fragments,
        # not when they're a sentence-initial modifier (e.g. "再悬停3秒",
        # "并向前飞5米"). We require them to NOT be in the first 4 chars
        # of the trimmed text.
        weak_markers = ('再', '并', ' and ')
        lt = user_text.strip().lower()
        for m in strong_markers:
            if m in lt:
                return None  # let LLM handle multi-step plan
        for m in weak_markers:
            idx = lt.find(m)
            if idx > 4:  # appears mid-sentence -> compound
                return None
        # English "and " at the very start (e.g. "and now land") is also a
        # compound connector to the previous instruction context — accept it.
        if lt.startswith('and '):
            return None

        text = ''.join(user_text.lower().split())
        if not text:
            return None

        if self._has_any(text, ('紧急停止', '急停', '刹停', '停机', 'emergencystop', 'estop')):
            return {'action': 'EMERGENCY_STOP', 'params': {}}
        if self._has_any(text, ('返航', '回家', '回到原点', '回原点', '回到起飞点',
                                '返回原点', '返回起飞点', '返回出发点',
                                'rtl', 'returnhome', 'gohome')):
            return {'action': 'RTL', 'params': {}}
        if self._has_any(text, ('降落', '着陆', '落地', 'land')):
            return {'action': 'LAND', 'params': {}}
        if self._has_any(text, ('悬停', '保持', '原地等', 'hover')):
            duration = self._extract_quantity(text, ('秒', 's'))
            return {'action': 'HOVER', 'params': {'duration': round(duration or 0.0, 2)}}
        if self._has_any(text, ('起飞', '升空', 'takeoff')):
            altitude = self._extract_quantity(text, ('米', 'm')) or self._auto_alt
            return {'action': 'TAKEOFF', 'params': {'altitude': round(abs(altitude), 2)}}

        turn_direction = self._relative_turn_direction(text)
        if turn_direction != 0:
            angle_deg = self._extract_quantity(text, ('度', '°')) or 30.0
            angle_deg = max(1.0, min(360.0, abs(angle_deg)))
            yaw_rate = 0.6 * turn_direction
            duration = max(0.5, math.radians(angle_deg) / abs(yaw_rate))
            return {
                'action': 'MOVE_VELOCITY',
                'params': {
                    'vx': 0.0,
                    'vy': 0.0,
                    'vz': 0.0,
                    'yaw_rate': round(yaw_rate, 2),
                    'duration': round(duration, 2),
                },
            }

        if self._has_any(text, ('到', '至', '飞往', '前往')) and self._has_any(text, ('高度', '坐标', '航点')):
            return None

        distance = self._extract_quantity(text, ('米', 'm'))
        if distance is None:
            return None
        distance = max(0.1, abs(distance))

        forward_terms = ('前进', '向前', '往前', '前飞', '朝前', '正前方', '前方')
        back_terms = ('后退', '向后', '往后', '后飞', '朝后', '后方')
        right_terms = ('右移', '向右', '往右', '右飞', '朝右', '右侧', '右边')
        left_terms = ('左移', '向左', '往左', '左飞', '朝左', '左侧', '左边')
        up_terms = ('上升', '升高', '向上', '往上', '上移', '拉高')
        down_terms = ('下降', '降低', '向下', '往下', '下移', '下去')

        dx = dy = dz = 0.0
        horizontal_hits = 0
        vertical_hits = 0
        if self._has_any(text, forward_terms):
            dx += distance
            horizontal_hits += 1
        if self._has_any(text, back_terms):
            dx -= distance
            horizontal_hits += 1
        if self._has_any(text, right_terms):
            dy += distance
            horizontal_hits += 1
        if self._has_any(text, left_terms):
            dy -= distance
            horizontal_hits += 1
        if self._has_any(text, up_terms):
            dz -= distance
            vertical_hits += 1
        if self._has_any(text, down_terms):
            dz += distance
            vertical_hits += 1

        if horizontal_hits + vertical_hits != 1:
            return None

        speed = 1.0 if vertical_hits else 2.0
        return {
            'action': 'MOVE_REL',
            'params': {
                'dx': round(dx, 2),
                'dy': round(dy, 2),
                'dz': round(dz, 2),
                'duration': round(max(0.5, distance / speed), 2),
            },
        }

    @staticmethod
    def _relative_vertical_move(user_text: str) -> Optional[Dict[str, Any]]:
        """Parse unambiguous relative altitude requests such as "降低3米"."""
        text = ''.join(user_text.lower().split())
        if '降落' in text:
            return None

        down_terms = ('降低', '下降', '向下', '往下', '下移', '下去')
        up_terms = ('升高', '上升', '向上', '往上', '上移', '拉高')
        wants_down = any(term in text for term in down_terms)
        wants_up = any(term in text for term in up_terms)
        if wants_down == wants_up:
            return None

        # "下降到3米" usually means an absolute altitude target, not a relative
        # displacement. Leave those cases to the LLM/GOTO logic.
        if any(term in text for term in ('到', '至', '为')):
            return None

        match = re.search(r'(\d+(?:\.\d+)?)\s*(?:米|m)?', text)
        if not match:
            return None

        distance_m = max(0.1, float(match.group(1)))
        dz_ned = distance_m if wants_down else -distance_m
        duration = max(0.5, distance_m / 1.0)
        return {
            'action': 'MOVE_REL',
            'params': {
                'dx': 0.0,
                'dy': 0.0,
                'dz': round(dz_ned, 2),
                'duration': round(duration, 2),
            },
        }

    @staticmethod
    def _relative_horizontal_move(user_text: str) -> Optional[Dict[str, Any]]:
        """Parse simple relative translations such as "左飞5米"."""
        text = ''.join(user_text.lower().split())
        if '转' in text or '旋' in text:
            return None

        directions = [
            (('前飞', '向前飞', '往前飞', '前进', '向前', '往前'), 1.0, 0.0),
            (('后飞', '向后飞', '往后飞', '后退', '向后', '往后'), -1.0, 0.0),
            (('右飞', '向右飞', '往右飞', '右移', '向右', '往右'), 0.0, 1.0),
            (('左飞', '向左飞', '往左飞', '左移', '向左', '往左'), 0.0, -1.0),
        ]
        matched = [(dx, dy) for terms, dx, dy in directions if any(term in text for term in terms)]
        if len(matched) != 1:
            return None

        match = re.search(r'(\d+(?:\.\d+)?)\s*(?:米|m)?', text)
        if not match:
            return None

        distance_m = max(0.1, float(match.group(1)))
        dx_sign, dy_sign = matched[0]
        return {
            'action': 'MOVE_REL',
            'params': {
                'dx': round(dx_sign * distance_m, 2),
                'dy': round(dy_sign * distance_m, 2),
                'dz': 0.0,
                'duration': round(max(0.5, distance_m / 2.0), 2),
            },
        }

    def _apply_relative_language_overrides(
        self,
        user_text: str,
        cmd: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Force clear natural-language relative motions to deterministic commands.

        The protocol keeps YAW_TO for explicit absolute headings. If a model
        still maps "右转90度" to YAW_TO, convert it to a timed yaw-rate command
        so operator language remains relative to the current heading. Likewise,
        vertical relative distance requests must keep NED sign conventions.

        Visual primitives (SEARCH / FIND_AND_GOTO) and other non-motion
        commands are left untouched — overrides only fire when the LLM
        actually picked a wrong motion primitive.
        """
        # Skip overrides for non-motion / visual / safety primitives.
        action = str(cmd.get('action', '')).upper()
        non_motion = {'SEARCH', 'FIND_AND_GOTO', 'TAKEOFF', 'LAND', 'HOVER',
                      'RTL', 'EMERGENCY_STOP', 'SET_SPEED'}
        if action in non_motion:
            return cmd

        horizontal_move = self._relative_horizontal_move(user_text)
        if horizontal_move is not None and action != 'MOVE_REL':
            self.get_logger().info(
                f'相对平移兜底：{cmd} -> {horizontal_move}（user="{user_text}"）'
            )
            return horizontal_move

        vertical_move = self._relative_vertical_move(user_text)
        if vertical_move is not None and action != 'MOVE_REL':
            self.get_logger().info(
                f'相对高度兜底：{cmd} -> {vertical_move}（user="{user_text}"）'
            )
            return vertical_move

        if action != 'YAW_TO':
            return cmd

        direction = self._relative_turn_direction(user_text)
        if direction == 0:
            return cmd

        params = dict(cmd.get('params', {}))
        angle_deg = abs(float(params.get('angle', 90.0)))
        angle_deg = max(1.0, min(360.0, angle_deg))
        yaw_rate = 0.6 * direction
        duration = max(0.5, math.radians(angle_deg) / abs(yaw_rate))
        converted = {
            'action': 'MOVE_VELOCITY',
            'params': {
                'vx': 0.0,
                'vy': 0.0,
                'vz': 0.0,
                'yaw_rate': yaw_rate,
                'duration': round(duration, 2),
            },
        }
        self.get_logger().info(
            f'相对转向兜底：{cmd} -> {converted}（user="{user_text}"）'
        )
        return converted

    # ── Publish ───────────────────────────────────────────────────────────────

    # ── WebUI 决策链透明化辅助方法 ────────────────────────────────────────────

    def _publish_webui_raw(self, raw: str) -> None:
        """向 /uav/llm_raw_plan 发布 LLM 原始输出（WebUI RAW PLAN Tab）。"""
        msg = String()
        msg.data = raw
        self._webui_raw_pub.publish(msg)

    def _on_request_tag(self, msg: String) -> None:
        """实验：runner 在发指令前先发 tag，下次 LLM 调用消费一次。"""
        tag = (msg.data or '').strip()
        self._pending_request_tag = tag if tag else None

    def _publish_token_usage(
        self,
        user_text: str,
        usage: Dict[str, Any],
        elapsed_sec: float,
    ) -> None:
        """实验：发布单次 LLM 调用的 token 用量与时延，供 scenario_runner 累计。

        消费 _pending_request_tag（runner 在每条指令前预先发布的标识）；缺省
        时回落 'auto-{epoch_ms}'，保证每条记录都能溯源到具体调用。
        """
        tag = self._pending_request_tag or f'auto-{int(time.time() * 1000)}'
        self._pending_request_tag = None
        record = {
            'ts': time.time(),
            'request_id': tag,
            'provider': usage.get('provider', self._provider),
            'model': usage.get('model', ''),
            'prompt_tokens': int(usage.get('prompt_tokens', 0) or 0),
            'completion_tokens': int(usage.get('completion_tokens', 0) or 0),
            'total_tokens': int(usage.get('total_tokens', 0) or 0),
            'elapsed_ms': round(float(elapsed_sec) * 1000.0, 1),
            'user_text': (user_text or '')[:200],
        }
        m = String()
        m.data = json.dumps(record, ensure_ascii=False)
        self._token_usage_pub.publish(m)

    def _publish_webui_guardrail(self, reason: str) -> None:
        """向 /uav/guardrail_log 发布安全拦截原因（WebUI GUARDRAIL Tab）。"""
        msg = String()
        msg.data = reason
        self._webui_guard_pub.publish(msg)

    def _publish_llm_info(self) -> None:
        """5Hz 广播 LLM 后端信息，供 WebUI TopBar / SystemHealth 显示。"""
        if self._provider == 'groq':
            model_short = self._groq_model
            backend = 'Groq'
        else:
            model_short = self._ollama_model
            backend = 'Ollama'
        info = json.dumps({
            'provider': backend,
            'model': model_short,
            'status': 'online',
        }, ensure_ascii=False)
        msg = String()
        msg.data = info
        self._llm_info_pub.publish(msg)

    def _publish_cmd(self, cmd: Dict[str, Any]) -> None:
        action = cmd.get('action', '?')
        params = cmd.get('params', {})
        # Final safety gate: block non-safety commands when system is offline
        if not self._system_online() and action not in SAFETY_PASS_ACTIONS:
            self._tui_print('SAFE', f'⚠ 安全门拦截：系统离线，{action} 未发送', color=_YELLOW)
            self.get_logger().warn(f'Blocked offline command: {action}')
            self._publish_webui_guardrail(f'系统离线，{action} 被拦截')
            return
        # WebUI: 发布通过验证的命令（VALIDATED PLAN Tab）
        vp_msg = String()
        vp_msg.data = json.dumps(cmd, ensure_ascii=False)
        self._webui_valid_pub.publish(vp_msg)
        msg = String()
        msg.data = json.dumps(cmd, ensure_ascii=False)
        self._cmd_pub.publish(msg)
        self._tui_print('UAV', f'{_BOLD}{action:<16s}{_RST} {params}')
        self.get_logger().debug(f'Published → {action}  {params}')

    # ── Sequential plan execution ─────────────────────────────────────────────

    # ── Closed-loop completion check for MOVE_REL / MOVE_VELOCITY ────────────

    # 完成检测阈值（NED 米 / m·s⁻¹ / 秒）
    _POS_REACHED_TOL   = 0.6
    _SPEED_SETTLED     = 0.15
    _SETTLE_HOLD_SEC   = 0.6
    _MIN_TIMEOUT_SEC   = 8.0
    _TIMEOUT_FACTOR    = 2.5
    _TIMEOUT_PAD_SEC   = 3.0

    def _wait_takeoff_settled(self, timeout: float = 25.0) -> bool:
        """Block until TAKEOFF settles or timeout. Returns True if settled.

        识别两条收敛信号（任一满足即可）：
          A) flight_phase 离开 TAKEOFF（bridge 端正常会清 takeoff_target_z_ned）
          B) 高度持续 _SETTLE_HOLD_SEC 进入容差（兜底：万一 bridge 不清状态）
          C) _abort_event 置位（用户 /stop）→ 提前返回 False
        """
        deadline = time.time() + timeout
        target_alt: Optional[float] = None
        alt_settled_since: Optional[float] = None

        while time.time() < deadline:
            if self._abort_event.is_set():
                return False
            # A) phase 切换 → 直接通过
            if self._flight_phase != 'TAKEOFF':
                time.sleep(0.4)
                return True

            tele = self._latest_telemetry or {}
            # 第一帧拿目标高度（bridge 在 publish_telemetry_status 里平铺）
            if target_alt is None:
                tz = tele.get('target_z_ned')
                if tz is not None:
                    try:
                        target_alt = -float(tz)
                    except (TypeError, ValueError):
                        target_alt = None

            # B) 高度容差 + 持续判据
            pos = tele.get('position') or {}
            try:
                cur_alt = -float(pos.get('z', 0.0))
            except (TypeError, ValueError):
                cur_alt = None
            if target_alt is not None and cur_alt is not None:
                if abs(cur_alt - target_alt) <= 0.5:
                    if alt_settled_since is None:
                        alt_settled_since = time.time()
                    elif time.time() - alt_settled_since >= self._SETTLE_HOLD_SEC:
                        self._tui_print(
                            'PLAN',
                            f'起飞高度收敛 ({cur_alt:.1f}/{target_alt:.1f}m)，'
                            f'但飞控仍报 TAKEOFF — 视为已完成',
                            color=_YELLOW,
                        )
                        return True
                else:
                    alt_settled_since = None

            time.sleep(0.2)

        self._tui_print(
            'PLAN', f'等待起飞超时（{timeout:.0f}s），仍按计划继续',
            color=_YELLOW,
        )
        return False

    def _read_ned_pose(self) -> Optional[Tuple[float, float, float, float]]:
        """Snapshot (x, y, z, heading_rad) from latest TELEMETRY; None if missing."""
        tele = self._latest_telemetry
        if not tele:
            return None
        pos = tele.get('position') or {}
        if pos.get('x') is None or pos.get('y') is None:
            return None
        try:
            x = float(pos['x']); y = float(pos['y']); z = float(pos.get('z', 0.0))
            hdg_deg = float(tele.get('heading_deg') or 0.0)
        except (TypeError, ValueError):
            return None
        return x, y, z, math.radians(hdg_deg)

    def _wait_move_done(self, action: str, params: Dict[str, Any],
                        duration: float) -> None:
        """Closed-loop wait for MOVE_REL / MOVE_VELOCITY.

        Strategy:
          1. Snapshot pose at dispatch.
          2. Compute target NED point (only meaningful for MOVE_REL where the
             user gave displacement; MOVE_VELOCITY has no fixed target so we
             rely on the settle path).
          3. Poll telemetry; finish on reached / settled / timeout.
          4. Emit Chinese feedback summarizing actual vs requested displacement.
        """
        start = self._read_ned_pose()
        if start is None:
            # 没有遥测：退化为纯时间等待（与旧逻辑一致）
            self.get_logger().warn(
                f'[CLOSED-LOOP] {action} 启动时无遥测，退化为时间等待 {duration:.1f}s'
            )
            time.sleep(max(duration + 1.2, 1.5))
            return
        x0, y0, z0, hdg0 = start

        # 目标点：仅 MOVE_REL（机体系位移→NED）有意义
        target_xyz: Optional[Tuple[float, float, float]] = None
        dx_req = dy_req = dz_req = 0.0
        if action == 'MOVE_REL':
            try:
                dx_req = float(params.get('dx', 0.0))
                dy_req = float(params.get('dy', 0.0))
                dz_req = float(params.get('dz', 0.0))
            except (TypeError, ValueError):
                dx_req = dy_req = dz_req = 0.0
            cos_h, sin_h = math.cos(hdg0), math.sin(hdg0)
            tx = x0 + cos_h * dx_req - sin_h * dy_req
            ty = y0 + sin_h * dx_req + cos_h * dy_req
            tz = z0 + dz_req  # body dz 与 NED z 同向（正=下）
            target_xyz = (tx, ty, tz)
            self.get_logger().info(
                f'[CLOSED-LOOP] MOVE_REL 目标 NED ({tx:.2f},{ty:.2f},{tz:.2f}) '
                f'起点 ({x0:.2f},{y0:.2f},{z0:.2f}) '
                f'请求位移 dx={dx_req:.2f} dy={dy_req:.2f} dz={dz_req:.2f}'
            )

        timeout = max(duration * self._TIMEOUT_FACTOR + self._TIMEOUT_PAD_SEC,
                      self._MIN_TIMEOUT_SEC)
        deadline = time.time() + timeout

        # 先让飞控登记新指令，避免误判旧的 IDLE 状态
        time.sleep(0.4)

        settled_since: Optional[float] = None
        outcome = 'timeout'
        last_pose: Tuple[float, float, float, float] = start

        while time.time() < deadline:
            if self._abort_event.is_set():
                outcome = 'aborted'
                break
            pose = self._read_ned_pose()
            if pose is None:
                time.sleep(0.15)
                continue
            last_pose = pose
            x, y, z, _ = pose
            tele = self._latest_telemetry or {}
            cmd_label = tele.get('command', '')
            vel = tele.get('velocity') or {}
            try:
                speed = math.sqrt(
                    float(vel.get('vx', 0.0)) ** 2
                    + float(vel.get('vy', 0.0)) ** 2
                    + float(vel.get('vz', 0.0)) ** 2
                )
            except (TypeError, ValueError):
                speed = 0.0

            # 判据 1：距目标 ≤ 容差
            if target_xyz is not None:
                tx, ty, tz = target_xyz
                err = math.sqrt((tx - x) ** 2 + (ty - y) ** 2 + (tz - z) ** 2)
                if err <= self._POS_REACHED_TOL:
                    outcome = 'reached'
                    break

            # 判据 2：飞控回到 HOVER/IDLE 且速度稳定
            if cmd_label in ('IDLE', 'HOVER', 'PLANNER_DONE') and speed < self._SPEED_SETTLED:
                if settled_since is None:
                    settled_since = time.time()
                elif time.time() - settled_since >= self._SETTLE_HOLD_SEC:
                    outcome = 'settled'
                    break
            else:
                settled_since = None

            time.sleep(0.15)

        # 计算实际位移（NED 系）→ 反投到机体系，便于人/LLM 理解
        x1, y1, z1, _ = last_pose
        actual_dx_ned = x1 - x0
        actual_dy_ned = y1 - y0
        actual_dz = z1 - z0
        # NED → body：用初始 heading 的逆旋转
        cos_h, sin_h = math.cos(hdg0), math.sin(hdg0)
        actual_dx_body =  cos_h * actual_dx_ned + sin_h * actual_dy_ned
        actual_dy_body = -sin_h * actual_dx_ned + cos_h * actual_dy_ned

        if action == 'MOVE_REL':
            res_xy = math.sqrt(
                (dx_req - actual_dx_body) ** 2 + (dy_req - actual_dy_body) ** 2
            )
            res_z = abs(dz_req - actual_dz)
            tag = {
                'reached':  '✓ 已到位',
                'settled':  '○ 已稳定',
                'timeout':  '✗ 超时未稳定',
                'aborted':  '⏹ 用户打断',
            }.get(outcome, outcome)
            self._tui_print(
                'VERIFY',
                f'{tag}  请求 dx={dx_req:.2f} dy={dy_req:.2f} dz={dz_req:.2f}  '
                f'实际 dx={actual_dx_body:.2f} dy={actual_dy_body:.2f} dz={actual_dz:.2f}  '
                f'残差 xy={res_xy:.2f}m z={res_z:.2f}m',
                color=_GREEN if outcome == 'reached' else _YELLOW,
            )
            # 中文反馈（用户 + LLM 都看得到）
            if outcome == 'reached':
                self._emit_feedback(
                    f'已抵达：实际前进 {actual_dx_body:+.1f}m、侧移 {actual_dy_body:+.1f}m、'
                    f'升降 {-actual_dz:+.1f}m（残差 {res_xy:.1f}m）'
                )
            elif outcome == 'settled':
                self._emit_feedback(
                    f'已停稳，但未完全到位：实际位移 {actual_dx_body:+.1f}m / '
                    f'{actual_dy_body:+.1f}m / {-actual_dz:+.1f}m（残差 {res_xy:.1f}m）'
                )
            elif outcome == 'aborted':
                # _abort_current_round 已经发了 HOVER 与中文反馈，这里只补技术细节
                pass
            else:
                self._emit_feedback(
                    f'位移指令超时：当前实际位移 {actual_dx_body:+.1f}m / '
                    f'{actual_dy_body:+.1f}m / {-actual_dz:+.1f}m，转入悬停'
                )
                # 超时即停：主动发 HOVER 取消 goto_target，
                # 否则 bridge 端 PLANNER_GOTO / GOTO_NED 会继续飞向目标。
                self._publish_cmd({'action': 'HOVER', 'params': {}})
                # 等飞控把 label 切回 HOVER 再让下一步开始
                hover_deadline = time.time() + 3.0
                while time.time() < hover_deadline:
                    tele = self._latest_telemetry or {}
                    if tele.get('command', '') in ('IDLE', 'HOVER'):
                        break
                    time.sleep(0.2)
        else:  # MOVE_VELOCITY
            self._tui_print(
                'VERIFY',
                f'MOVE_VELOCITY {outcome}  位移 dx={actual_dx_body:.2f} '
                f'dy={actual_dy_body:.2f} dz={actual_dz:.2f}',
                color=_GREEN if outcome != 'timeout' else _YELLOW,
            )

    def _wait_command_done(self, action: str, params: Dict[str, Any]) -> None:
        """Block (in thread pool) until the command completes or times out."""
        if action in ('SET_SPEED', 'EMERGENCY_STOP'):
            return  # immediate; no wait needed

        # SEARCH (visual observation): wait for label to leave SEARCHING_VISUAL
        # text_command_bridge sets active_command_label='SEARCHING_VISUAL' while
        # the YOLO observer is collecting frames; on timeout (~8s) it falls back
        # to IDLE/HOVER and publishes SEARCH_RESULT.
        if action == 'SEARCH':
            deadline = time.time() + 12.0  # bridge timeout is 8s + safety margin
            time.sleep(0.5)
            while time.time() < deadline:
                if self._abort_event.is_set():
                    return
                tele = self._latest_telemetry
                if tele and tele.get('command', '') in ('IDLE', 'HOVER'):
                    time.sleep(0.3)  # extra settle for SEARCH_RESULT to arrive
                    return
                time.sleep(0.3)
            return

        # FIND_AND_GOTO: wait for either SEARCH_FOUND→GOTO_NED→IDLE or timeout
        if action == 'FIND_AND_GOTO':
            deadline = time.time() + 60.0  # 20s search + up to 40s flight
            time.sleep(0.5)
            while time.time() < deadline:
                if self._abort_event.is_set():
                    return
                tele = self._latest_telemetry
                if tele and tele.get('command', '') in ('IDLE', 'HOVER'):
                    return
                time.sleep(0.3)
            return

        duration = float(params.get('duration', 0.0))

        # MOVE_REL / MOVE_VELOCITY: 闭环位置校验
        # ──────────────────────────────────────────────────────────────────
        # 旧逻辑：time.sleep(duration + 1.2)（纯开环、不校验是否真到位）
        # 新逻辑：发指令前 snapshot 当前 NED 位置与 heading；把机体系 (dx,dy)
        # 旋到 NED 算出目标点；边等边轮询遥测。完成判据三选一：
        #   1) 距目标 ≤ POS_REACHED_TOL（默认 0.6 m）→ reached
        #   2) 飞控状态已回 IDLE/HOVER 且速度 < SPEED_SETTLED 持续 SETTLE_HOLD
        #      → settled（覆盖 MOVE_VELOCITY 直驱路径，无目标点收敛判据）
        #   3) 超时 max(duration*2.5 + 3, 8) s → timeout
        # 完成后向中文反馈通道汇报"实际位移 vs 期望 vs 残差"，
        # 让 _execute_plan 的下一步在真正稳定后再开始。
        if action in ('MOVE_REL', 'MOVE_VELOCITY'):
            self._wait_move_done(action, params, duration)
            return

        # Timed actions (HOVER/ORBIT 等仍按时间等待 + 稳定缓冲)
        if action in ('HOVER', 'ORBIT') and duration > 0:
            # 不能用 time.sleep 一口气睡，否则 /stop 期间打不断
            end = time.time() + duration + 1.2
            while time.time() < end:
                if self._abort_event.is_set():
                    return
                time.sleep(0.2)
            return

        if action in ('RTL', 'LAND'):
            # Wait until DISARMED (drone has landed)
            deadline = time.time() + 60.0
            while time.time() < deadline:
                if self._abort_event.is_set():
                    return
                if not self._is_armed:
                    time.sleep(1.0)  # extra settle
                    return
                time.sleep(0.5)
            return

        if action == 'TAKEOFF':
            target_alt = float(params.get('altitude', self._auto_alt))
            deadline = time.time() + 20.0
            time.sleep(1.0)
            while time.time() < deadline:
                if self._abort_event.is_set():
                    return
                pos = (self._latest_telemetry.get('position') or {}) \
                    if self._latest_telemetry else {}
                alt_m = -float(pos.get('z', 0))
                if abs(alt_m - target_alt) < 0.6:
                    time.sleep(0.5)
                    return
                time.sleep(0.3)
            return

        # Event-based (GOTO_NED, YAW_TO, ORBIT without duration):
        # watch TELEMETRY until command transitions back to IDLE/HOVER
        # 避障规划模式下 GOTO_NED 经 EGO-Planner 绕障，通常耗时更长，超时放宽到 90s。
        # 规划器完成（PLANNER_GOTO → HOVER）或直飞完成（GOTO_NED → HOVER）均返回。
        if action == 'GOTO_NED' and self._enable_planner:
            timeout = 90.0
            done_cmds = ('IDLE', 'HOVER', 'PLANNER_DONE')
        else:
            timeout = 30.0
            done_cmds = ('IDLE', 'HOVER')
        deadline = time.time() + timeout
        time.sleep(0.5)  # let text_command_bridge register the new command
        while time.time() < deadline:
            if self._abort_event.is_set():
                return
            tele = self._latest_telemetry
            if tele and tele.get('command', '') in done_cmds:
                return
            time.sleep(0.3)

    def _execute_plan(self, commands: list, user_text: str = '') -> None:
        """Run in thread pool: publish each command and wait for completion.

        Provides Chinese feedback after each step and at plan end.
        Auto-prepends TAKEOFF if UAV is on GROUND and the first step is a
        flight/observe action — guarantees the closed-loop arming → climb →
        next-step sequence even when the LLM omits TAKEOFF.
        """
        # ── Auto-TAKEOFF prepend for grounded plans ─────────────────────────
        if commands and self._flight_phase == 'GROUND':
            first_action = str(commands[0].get('action', '')).upper()
            if first_action not in ('TAKEOFF', 'LAND', 'RTL', 'EMERGENCY_STOP', 'HOVER'):
                self.get_logger().info(
                    f'[PLAN] UAV grounded; prepending TAKEOFF({self._auto_alt}m) before plan'
                )
                commands = [{'action': 'TAKEOFF',
                             'params': {'altitude': self._auto_alt}}] + list(commands)

        # ── 起飞未完成时阻塞：bridge 的 publish_active_command 在
        # takeoff_target_z_ned!=None 时优先吃 TAKEOFF 速度，会忽略后续的
        # goto_target，导致 MOVE 指令被吞掉。这里在 plan 启动前等 TAKEOFF 收敛。
        first_action = (str(commands[0].get('action', '')).upper()
                        if commands else '')
        if (self._flight_phase == 'TAKEOFF'
                and first_action not in ('TAKEOFF', 'LAND', 'RTL',
                                         'EMERGENCY_STOP', 'HOVER')):
            self._tui_print(
                'PLAN', '起飞尚未完成，等待 HOVER 稳定后再执行后续指令…',
                color=_YELLOW,
            )
            self._wait_takeoff_settled()

        total = len(commands)
        if total > 1:
            self._emit_feedback(f'已规划 {total} 步任务，开始执行')
        for i, cmd in enumerate(commands, 1):
            if self._abort_event.is_set():
                self._tui_print(
                    'PLAN', f'已用户打断，第 {i}/{total} 步起未执行',
                    color=_YELLOW,
                )
                self._emit_feedback(f'任务已被打断，剩余 {total - i + 1} 步未执行')
                return
            validated = self._parse_and_validate_single(cmd)
            if not validated:
                self._tui_print('PLAN', f'第{i}/{total}步校验失败，跳过: {cmd}', color=_YELLOW)
                continue
            # Relative-language overrides are only safe for SINGLE-step inputs
            # where the LLM may mis-map a clear NL phrase ("右转90度" -> YAW_TO).
            # In a plan, each step is its own primitive and reusing the full
            # user_text against every step would reapply the override and clobber
            # later steps (e.g. SEARCH -> MOVE_REL).  Skip overrides for plans.
            if total == 1:
                validated = self._apply_relative_language_overrides(user_text, validated)
            action = validated.get('action', '?')
            self._tui_print('PLAN', f'{i}/{total}  {_BOLD}{action}{_RST}  {validated.get("params", {})}')
            self._publish_cmd(validated)
            # Wait for completion before next step (or before final report)
            self._wait_command_done(action, validated.get('params', {}))
            if self._abort_event.is_set():
                self._tui_print(
                    'PLAN', f'第 {i}/{total} 步执行中被用户打断',
                    color=_YELLOW,
                )
                self._emit_feedback(
                    f'任务已被打断，第 {i}/{total} 步未确认完成'
                )
                return
            if i < total:
                self._emit_feedback(f'第 {i}/{total} 步（{action}）已完成')
        self._emit_feedback('任务已完成')


def _read_line(prompt: str, default: str = '') -> str:
    """Read a line from stdin, returning default on EOFError / empty input."""
    try:
        val = input(prompt).strip()
        return val if val else default
    except (EOFError, KeyboardInterrupt):
        return default


def _arrow_select(
    prompt: str,
    options: list,
    default_idx: int = 0,
    *,
    viewport: bool = False,
) -> int:
    """Interactive arrow-key single-choice menu.

    options: list of str or (label, detail) tuples.
    Returns the selected index, or default_idx if stdin is not a TTY.

    viewport: if True and the list is longer than the terminal can show at once,
    only a sliding window of rows is drawn so every option remains reachable
    via arrow keys (avoids huge scrollback and broken redraws on small terminals).
    """
    try:
        import termios
        import tty
    except ImportError:
        # Non-Unix fallback: just return default
        return default_idx

    if not sys.stdin.isatty():
        return default_idx

    n = len(options)
    idx = max(0, min(default_idx, n - 1))

    def _label(o: Any) -> str:
        return o[0] if isinstance(o, tuple) else str(o)

    def _detail(o: Any) -> str:
        return o[1] if isinstance(o, tuple) and len(o) > 1 else ''

    pad = max(len(_label(o)) for o in options)

    try:
        term_h = max(12, shutil.get_terminal_size(fallback=(80, 24)).lines)
    except Exception:
        term_h = 24
    # Reserve lines already printed (prompt + blank) + footer inside the menu block
    max_vis = max(6, min(n, term_h - 10))
    use_vp = viewport and n > max_vis

    def _render(cur: int, start: int) -> list:
        rows = []
        if use_vp:
            end = min(start + max_vis, n)
            vis_range = range(start, end)
        else:
            vis_range = range(n)
        for i in vis_range:
            o = options[i]
            lbl = _label(o)
            det = _detail(o)
            if i == cur:
                row = f'  \033[32m❯\033[0m \033[1m{lbl:<{pad}}\033[0m'
            else:
                row = f'    {lbl:<{pad}}'
            if det:
                row += f'  \033[90m{det}\033[0m'
            rows.append(row)
        if use_vp:
            end = min(start + max_vis, n)
            rows.append(
                f'\033[90m  第 {start + 1}–{end} 项 / 共 {n} 项'
                f'（↑↓ 浏览全部）\033[0m'
            )
        rows.append('\033[90m  ↑↓ 移动   Enter 确认   Ctrl+C 取消\033[0m')
        return rows

    start = 0
    if use_vp:
        start = max(0, min(idx - max_vis // 2, n - max_vis))

    print(f'\n  {prompt}\n')
    lines = _render(idx, start)
    for line in lines:
        print(line)
    total = len(lines)

    fd  = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while True:
            key = sys.stdin.read(1)
            if key == '\r':
                break
            if key == '\x03':
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
                sys.stdout.write('\r\n')
                sys.stdout.flush()
                raise KeyboardInterrupt
            if key == '\x1b':
                seq = sys.stdin.read(2)
                if seq == '[A':
                    idx = (idx - 1) % n
                elif seq == '[B':
                    idx = (idx + 1) % n
                else:
                    continue
            else:
                continue
            if use_vp:
                if idx < start:
                    start = idx
                elif idx >= start + max_vis:
                    start = idx - max_vis + 1
                start = max(0, min(start, n - max_vis))
            # Redraw: cursor up total lines, overwrite each line
            sys.stdout.write(f'\033[{total}A')
            for line in _render(idx, start):
                sys.stdout.write(f'\r\033[K{line}\r\n')
            sys.stdout.flush()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

    print(f'\n  \033[90m已选择\033[0m  \033[1;32m{_label(options[idx])}\033[0m\n')
    return idx


def _fetch_ollama_models(host: str, timeout: float = 5.0) -> Optional[list]:
    """Fetch installed models from Ollama /api/tags.

    Returns list of (name, size_str) tuples sorted by size descending,
    or None on any error (caller should fall back to preset list).
    """
    try:
        req = urllib.request.Request(
            f'{host}/api/tags',
            headers={'Accept': 'application/json'},
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = json.loads(resp.read())
        models = data.get('models', [])
        if not models:
            return None
        result = []
        for m in sorted(models, key=lambda x: x.get('size', 0), reverse=True):
            name = (m.get('name') or m.get('model') or m.get('remote_model') or '')
            name = str(name).strip()
            if not name:
                continue
            size_b = m.get('size', 0)
            size_str = (f'{size_b / 1e9:.1f} GB' if size_b >= 1e9
                        else f'{size_b / 1e6:.0f} MB')
            result.append((name, size_str))
        return result or None
    except Exception:
        return None


def _interactive_select() -> Dict[str, Any]:
    """Interactive provider/model selection, runs synchronously before ROS init.

    Returns a dict with the user's configuration choices.
    Returns an empty dict if stdin is not a TTY or provider is already specified
    via command line (non-interactive launch context).
    """
    if not sys.stdin.isatty():
        return {}
    if any('llm_provider' in arg for arg in sys.argv):
        return {}

    env_groq_key     = os.environ.get('GROQ_API_KEY',       '')

    print('\n  UAV LLM 飞控终端\n')

    # ── Provider selection ────────────────────────────────────────────────────
    provider_opts = [
        ('Groq Cloud', '云端推理，低延迟，需要 API Key'),
        ('Ollama',     '本地 / 远程私有化部署，无需 API Key'),
    ]
    p_idx = _arrow_select('选择 LLM 推理后端', provider_opts, default_idx=1)
    provider = 'groq' if p_idx == 0 else 'ollama'

    cfg: Dict[str, Any] = {'provider': provider}

    # ── Groq branch ──────────────────────────────────────────────────────────
    if provider == 'groq':
        custom_opt = ('自定义…', '手动输入模型名')
        groq_opts  = list(_GROQ_PRESETS) + [custom_opt]
        m_idx = _arrow_select('选择 Groq 模型', groq_opts, default_idx=0)
        if m_idx == len(_GROQ_PRESETS):
            cfg['groq_model'] = _read_line('  模型名称: ', _GROQ_PRESETS[0][0])
        else:
            cfg['groq_model'] = _GROQ_PRESETS[m_idx][0]

        if env_groq_key:
            masked = env_groq_key[:8] + '…' + env_groq_key[-4:]
            #print(f'  \033[90m已检测到 GROQ_API_KEY 环境变量  ({masked})\033[0m')
            raw = _read_line('  按 Enter 使用，或输入新 Key: ', '')
            cfg['groq_api_key'] = raw or env_groq_key
        else:
            print('  \033[33m未检测到 GROQ_API_KEY 环境变量\033[0m')
            print('  \033[90m永久配置方法（推荐）:\033[0m')
            print('  \033[90m  echo \'export GROQ_API_KEY="gsk_..."\' >> ~/.bashrc\033[0m')
            print('  \033[90m  source ~/.bashrc\033[0m')
            raw = _read_line('  本次输入 Key（直接回车跳过）: ', '')
            cfg['groq_api_key'] = raw
            if not raw:
                print('  \033[33m⚠  未提供 API Key，发送指令时会报错\033[0m')

    # ── Ollama branch ─────────────────────────────────────────────────────────
    else:
        print(f'  Ollama 主机地址  \033[90m当前: {_DEFAULT_OLLAMA_HOST}\033[0m')
        raw = _read_line('  按 Enter 保留，或输入新地址: ', '')
        cfg['ollama_host'] = raw or _DEFAULT_OLLAMA_HOST
        print()

        # Fetch installed models; fall back to presets on failure
        print(f'  \033[90m正在从 {cfg["ollama_host"]} 获取已安装模型…\033[0m', end='', flush=True)
        fetched = _fetch_ollama_models(cfg['ollama_host'])
        if fetched:
            print(
                f'\r\033[K  \033[90m从 /api/tags 获取 {len(fetched)} 个模型'
                f'（列表已完整展示，可用 ↑↓ 逐项选择）\033[0m'
            )
            ollama_opts: list = fetched
        else:
            print(f'\r\033[K  \033[90m获取失败，使用预设模型列表\033[0m')
            ollama_opts = list(_OLLAMA_PRESETS)

        # Mark the configured default model and compute its default index
        marked_opts = []
        default_m = 0
        for i, (name, detail) in enumerate(ollama_opts):
            if name == _DEFAULT_OLLAMA_MODEL:
                marked_opts.append((name, f'{detail}  \033[33m◀ 当前\033[0m'))
                default_m = i
            else:
                marked_opts.append((name, detail))
        marked_opts.append(('自定义…', '手动输入模型名'))

        m_idx = _arrow_select(
            '选择 Ollama 模型', marked_opts, default_idx=default_m, viewport=True
        )
        if m_idx == len(ollama_opts):
            cfg['ollama_model'] = _read_line('  模型名称: ', _DEFAULT_OLLAMA_MODEL)
        else:
            cfg['ollama_model'] = ollama_opts[m_idx][0]

    # ── 解析模式选择 ──────────────────────────────────────────────────────────
    print()
    parser_opts = [
        ('action', 'LLM 直接产出任务原语 JSON / plan，支持多步组合（推荐）'),
        ('intent', '小模型语义槽位解析，再编译为单步原语，仅支持单步任务'),
    ]
    # action 模式作为默认（更通用，支持 plan）
    parser_default = 1 if any('parser_mode:=intent' in a for a in sys.argv) else 0
    pm_idx = _arrow_select('解析模式', parser_opts, default_idx=parser_default)
    cfg['parser_mode'] = parser_opts[pm_idx][0]

    # ── 避障规划模式选择 ──────────────────────────────────────────────────────
    print()
    planner_opts = [
        ('启用（EGO-Planner）',  'GOTO/飞往 → 规划器绕障导航，需已启动规划节点'),
        ('关闭（直接速度控制）', 'GOTO/飞往 → P 控制器直飞，速度快，无绕障'),
    ]
    # 默认启用 EGO-Planner（除非命令行显式 -p enable_planner:=false）
    planner_default = 1 if any('enable_planner:=false' in a or 'enable_planner:=False' in a
                               for a in sys.argv) else 0
    p_idx = _arrow_select('避障规划模式', planner_opts, default_idx=planner_default)
    cfg['enable_planner'] = (p_idx == 0)

    # ── Summary ───────────────────────────────────────────────────────────────
    print(f'  \033[90m─────────────────────────────\033[0m')
    print(f'  后端   {cfg["provider"].upper()}')
    if provider == 'groq':
        print(f'  模型   {cfg.get("groq_model", "?")}')
        print(f'  Key    {"✓ 已设置" if cfg.get("groq_api_key") else "✗ 未设置 ⚠"}')
    else:
        print(f'  主机   {cfg.get("ollama_host", "?")}')
        print(f'  模型   {cfg.get("ollama_model", "?")}')
    print(f'  解析   {cfg.get("parser_mode", "?")}')
    planner_label = '✓ 启用（EGO-Planner）' if cfg.get('enable_planner') else '○ 关闭（直飞）'
    print(f'  规划   {planner_label}')
    print(f'  \033[90m─────────────────────────────\033[0m\n')

    return cfg


def main(args=None) -> None:
    # Interactive provider/model selection runs BEFORE ROS init so stdin is
    # available for synchronous blocking I/O without interfering with the spin loop.
    config = _interactive_select()

    rclpy.init(args=args)
    node = LLMClient(config_override=config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
