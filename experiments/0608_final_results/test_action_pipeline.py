#!/usr/bin/env python3
"""End-to-end smoke test for the action-mode pipeline.

What this script does (entirely offline from ROS):
  1. Build the *exact* system prompt that LLMClient sends in action mode.
  2. Send a battery of realistic Chinese/English instructions to each of
     the 4 Ollama models without `format:json` (free-form output).
  3. Run the same robust 3-level extraction algorithm used in production.
  4. Check action aliases and allowed names. This does not verify parameters
     or whether the autopilot would accept a command.
  5. Simulate the Chinese feedback dispatcher on synthetic SEARCH_RESULT /
     SEARCH_FOUND / MAPPED events to confirm the templates render.

This test needs Ollama but does not start ROS or verify flight behaviour.
"""
from __future__ import annotations

import json
import os
import re
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

OLLAMA_HOST = os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/')
MODELS = ['qwen3:8b', 'ministral-3:8b', 'phi4-mini:3.8b', 'qwen2.5-coder:7b']

ALLOWED_ACTIONS = frozenset({
    'TAKEOFF', 'LAND', 'HOVER', 'MOVE_VELOCITY', 'MOVE_REL',
    'GOTO_NED', 'ORBIT', 'YAW_TO', 'RTL', 'EMERGENCY_STOP', 'SET_SPEED',
    'FIND_AND_GOTO', 'SEARCH',
})

_ACTION_ALIASES: Dict[str, str] = {
    'TAKE_OFF': 'TAKEOFF', 'LIFTOFF': 'TAKEOFF', 'LAUNCH': 'TAKEOFF',
    'LANDING': 'LAND', 'SET_DOWN': 'LAND',
    'STOP': 'HOVER', 'WAIT': 'HOVER', 'HOLD': 'HOVER', 'STAY': 'HOVER', 'PAUSE': 'HOVER',
    'MOVE': 'MOVE_REL', 'FLY': 'MOVE_REL', 'GO': 'MOVE_REL',
    'GOTO': 'GOTO_NED', 'GO_TO': 'GOTO_NED', 'FLY_TO': 'GOTO_NED',
    'NAVIGATE': 'GOTO_NED', 'WAYPOINT': 'GOTO_NED',
    'VELOCITY': 'MOVE_VELOCITY', 'MOVE_VEL': 'MOVE_VELOCITY',
    'ROTATE': 'YAW_TO', 'TURN': 'YAW_TO', 'YAW': 'YAW_TO', 'HEADING': 'YAW_TO',
    'RETURN': 'RTL', 'GO_HOME': 'RTL', 'HOME': 'RTL', 'RETURN_HOME': 'RTL',
    'EMERGENCY': 'EMERGENCY_STOP', 'ABORT': 'EMERGENCY_STOP', 'KILL': 'EMERGENCY_STOP',
    'FIND': 'FIND_AND_GOTO', 'LOCATE': 'FIND_AND_GOTO',
    'SCAN': 'SEARCH', 'LOOK': 'SEARCH', 'CHECK': 'SEARCH', 'INVESTIGATE': 'SEARCH',
}


# ── Pull the live system prompt from llm_client.py ────────────────────────────

def _load_system_prompt() -> str:
    root = Path(__file__).resolve().parents[2]
    src = (root / 'ros2/src/hw_insight/hw_insight/llm_client.py').read_text(encoding='utf-8')
    m = re.search(r'_SYSTEM_PROMPT_TEMPLATE\s*=\s*"""(.*?)"""', src, re.DOTALL)
    if not m:
        raise RuntimeError('cannot locate _SYSTEM_PROMPT_TEMPLATE in llm_client.py')
    return m.group(1).format(
        auto_alt=6.0,
        max_altitude=30.0,
        max_speed=3.0,
        arming_state='DISARMED',
        flight_phase='GROUND',
        telemetry_block='alt=0.0m x=0.0 y=0.0 hdg=0deg cmd=IDLE',
    )


# ── Robust JSON extraction (mirrors llm_client.py) ────────────────────────────

def _strip_fences(text: str) -> str:
    text = re.sub(r'```(?:json)?\s*', '', text)
    text = re.sub(r'<think>.*?</think>', '', text, flags=re.DOTALL)
    return text.strip()


def _balanced_candidates(text: str) -> List[str]:
    out, depth, start = [], 0, -1
    for i, ch in enumerate(text):
        if ch == '{':
            if depth == 0:
                start = i
            depth += 1
        elif ch == '}':
            depth -= 1
            if depth == 0 and start != -1:
                out.append(text[start:i + 1])
                start = -1
    out.sort(key=len, reverse=True)
    return out


def extract_json_robust(raw: str) -> Tuple[Optional[Dict[str, Any]], str]:
    """Return (parsed_dict_or_None, level_used_or_'fail')."""
    text = _strip_fences(raw)
    try:
        obj = json.loads(text)
        if isinstance(obj, dict):
            return obj, 'L1'
    except json.JSONDecodeError:
        pass
    for cand in _balanced_candidates(text):
        try:
            obj = json.loads(cand)
            if isinstance(obj, dict) and ('action' in obj or 'plan' in obj):
                return obj, 'L2'
        except json.JSONDecodeError:
            continue
    for pat in [
        r'\{[^{}]*"action"\s*:\s*"[^"]+?"[^{}]*\}',
        r'\{\s*"plan"\s*:\s*\[[\s\S]*?\]\s*\}',
    ]:
        m = re.search(pat, text, re.DOTALL)
        if m:
            try:
                obj = json.loads(m.group())
                if isinstance(obj, dict):
                    return obj, 'L3'
            except json.JSONDecodeError:
                continue
    return None, 'fail'


def _normalize_action(s: str) -> str:
    return _ACTION_ALIASES.get(s.strip().upper(), s.strip().upper())


def extract_actions(obj: Dict[str, Any]) -> List[str]:
    if not isinstance(obj, dict):
        return []
    if 'plan' in obj and isinstance(obj['plan'], list):
        if not all(isinstance(step, dict) for step in obj['plan']):
            return []
        return [_normalize_action(str(s.get('action', ''))) for s in obj['plan']]
    return [_normalize_action(str(obj.get('action', '')))]


def schema_valid(actions: List[str]) -> bool:
    return bool(actions) and all(a in ALLOWED_ACTIONS for a in actions)


# ── Feedback simulator (mirrors _dispatch_event_feedback) ─────────────────────

def simulate_feedback(events: List[Dict[str, Any]]) -> List[str]:
    out = []
    for e in events:
        st = e.get('status', '')
        info = e.get('info') or {}
        target = e.get('target') or e.get('command') or ''
        if st == 'SEARCH_RESULT':
            q = info.get('query', '目标')
            findings = info.get('findings') or []
            n = info.get('count', len(findings))
            if n == 0:
                out.append(f'搜索完成，未发现 {q}')
            elif n == 1 and findings:
                f0 = findings[0]
                out.append(f'已找到 1 个 {f0["label"]}（置信度 {f0["score"]:.2f}）')
            else:
                by = {}
                for f in findings:
                    by[f.get('label', q)] = by.get(f.get('label', q), 0) + 1
                summary = '、'.join(f'{n} 个 {l}' for l, n in by.items())
                out.append(f'已找到 {summary}')
        elif st == 'SEARCH_FOUND':
            label = info.get('label', '目标')
            score = info.get('score', 0.0)
            depth = info.get('depth_m', 0.0)
            out.append(f'已发现目标 {label}（置信度 {score:.2f}，距离 {depth:.1f}m），正在前往')
        elif st == 'SEARCH_FAILED' and info.get('reason') == 'timeout':
            q = info.get('query', '目标')
            out.append(f'搜索超时，未发现 {q}')
        elif st == 'TELEMETRY' and target == 'GOTO_NED_ARRIVED':
            x, y = info.get('x', 0.0), info.get('y', 0.0)
            out.append(f'已抵达目标位置（北 {x:.1f}m，东 {y:.1f}m）')
        elif st == 'MAPPED':
            a = info.get('action', target)
            if a == 'TAKEOFF':
                alt = float(info.get('altitude', 6.0))
                out.append(f'已收到起飞指令，目标高度 {alt:.1f}m')
            elif a == 'LAND':
                out.append('已收到降落指令')
            elif a == 'RTL':
                out.append('已收到返航指令')
            elif a == 'EMERGENCY_STOP':
                out.append('紧急停止已触发')
    return out


# ── LLM call ──────────────────────────────────────────────────────────────────

def call_ollama(model: str, system: str, user: str, timeout: int = 120) -> Tuple[str, float]:
    payload = json.dumps({
        'model': model,
        'messages': [
            {'role': 'system', 'content': system},
            {'role': 'user', 'content': user},
        ],
        'stream': False,
        'options': {'temperature': 0.1, 'top_p': 0.9},
    }).encode()
    req = urllib.request.Request(
        f'{OLLAMA_HOST}/api/chat',
        data=payload,
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        body = json.loads(resp.read())
    return body['message']['content'].strip(), time.time() - t0


# ── Test scenarios ────────────────────────────────────────────────────────────

SCENARIOS = [
    {
        'id': 'S1',
        'desc': '简单单步:起飞',
        'user': '起飞到5米',
        'expected_actions': [['TAKEOFF']],
    },
    {
        'id': 'S2',
        'desc': '中文复合指令:起飞+视觉搜索(用户原话)',
        'user': '起飞，帮我查找一下前方是否有违停车辆',
        'expected_actions': [['TAKEOFF', 'SEARCH']],
    },
    {
        'id': 'S3',
        'desc': '中文复合:起飞+飞向目标',
        'user': '起飞然后飞到那辆红色车旁边',
        'expected_actions': [['TAKEOFF', 'FIND_AND_GOTO']],
    },
    {
        'id': 'S4',
        'desc': '英文视觉问句(纯观察)',
        'user': 'Is there a person in front of me',
        'expected_actions': [['SEARCH']],
    },
    {
        'id': 'S5',
        'desc': '相对运动(单步)',
        'user': '向前飞10米',
        'expected_actions': [['MOVE_REL']],
    },
    {
        'id': 'S6',
        'desc': '相对转向(应该是 MOVE_VELOCITY 不是 YAW_TO)',
        'user': '右转90度',
        'expected_actions': [['MOVE_VELOCITY']],
    },
    {
        'id': 'S7',
        'desc': '安全指令:返航',
        'user': 'Return home now',
        'expected_actions': [['RTL']],
    },
    {
        'id': 'S8',
        'desc': '复合三步:起飞+移动+悬停',
        'user': '起飞,向前飞5米,然后悬停3秒',
        'expected_actions': [['TAKEOFF', 'MOVE_REL', 'HOVER']],
    },
]


def main() -> None:
    system = _load_system_prompt()
    print(f'system prompt length = {len(system)} chars')
    print(f'models = {MODELS}\n')

    results: Dict[str, List[Dict[str, Any]]] = {m: [] for m in MODELS}

    for sc in SCENARIOS:
        print(f'\n{"="*78}')
        print(f'  [{sc["id"]}] {sc["desc"]}')
        print(f'  USER: {sc["user"]}')
        print(f'  EXPECT actions ∈ {sc["expected_actions"]}')
        print(f'{"="*78}')
        for model in MODELS:
            try:
                raw, dt = call_ollama(model, system, sc['user'])
            except Exception as e:
                print(f'  {model:<22} ERROR {e}')
                continue
            obj, level = extract_json_robust(raw)
            actions = extract_actions(obj) if obj else []
            valid = schema_valid(actions)
            match = actions in sc['expected_actions']
            ok_json = '✓' if obj is not None else '✗'
            ok_schema = '✓' if valid else '✗'
            ok_match = '✓' if match else '✗'
            print(f'  {model:<22} {dt:>5.1f}s  ext={level:<4} {ok_json}JSON {ok_schema}schema {ok_match}match  '
                  f'actions={actions}')
            if not match:
                # Show raw for debugging
                preview = raw.replace('\n', ' ')[:120]
                print(f'    raw: {preview}')
            results[model].append({
                'id': sc['id'], 'level': level, 'json': obj is not None,
                'schema': valid, 'match': match, 'actions': actions,
                'latency': dt, 'raw': raw,
            })

    # ── Aggregate ────────────────────────────────────────────────────────────
    print(f'\n\n{"="*78}')
    print(f'  AGGREGATE SUMMARY  ({len(SCENARIOS)} scenarios)')
    print(f'{"="*78}')
    print(f'  {"Model":<22}  {"R_JSON":>6} {"R_schema":>9} {"R_match":>8} {"AvgLat":>8} {"L1":>4} {"L2":>4} {"L3":>4} {"fail":>5}')
    for model in MODELS:
        rs = results[model]
        if len(rs) != len(SCENARIOS):
            print(f'  {model:<22} incomplete: {len(rs)}/{len(SCENARIOS)} replies')
            continue
        n = len(rs)
        rj = sum(r['json'] for r in rs) / n
        rs_ = sum(r['schema'] for r in rs) / n
        rm = sum(r['match'] for r in rs) / n
        avg = sum(r['latency'] for r in rs) / n
        from collections import Counter
        lvl = Counter(r['level'] for r in rs)
        print(f'  {model:<22}  {rj:>5.0%}  {rs_:>8.0%} {rm:>7.0%} {avg:>6.2f}s '
              f'{lvl.get("L1",0):>4} {lvl.get("L2",0):>4} {lvl.get("L3",0):>4} {lvl.get("fail",0):>5}')

    # ── Feedback simulation ─────────────────────────────────────────────────
    print(f'\n{"="*78}')
    print(f'  FEEDBACK TEMPLATE TEST')
    print(f'{"="*78}')
    test_events = [
        {'status': 'MAPPED', 'target': 'TAKEOFF',
         'info': {'action': 'TAKEOFF', 'altitude': 6.0}},
        {'status': 'SEARCH_RESULT', 'target': 'SEARCH',
         'info': {'query': 'car', 'count': 0, 'findings': []}},
        {'status': 'SEARCH_RESULT', 'target': 'SEARCH',
         'info': {'query': 'car', 'count': 1, 'findings': [
             {'label': 'car', 'score': 0.78, 'depth_m': 8.4,
              'x_world': 1.0, 'y_world': 5.0, 'z_world': 0.0}]}},
        {'status': 'SEARCH_RESULT', 'target': 'SEARCH',
         'info': {'query': 'car', 'count': 3, 'findings': [
             {'label': 'car', 'score': 0.8}, {'label': 'car', 'score': 0.6},
             {'label': 'truck', 'score': 0.55}]}},
        {'status': 'SEARCH_FOUND', 'target': 'FIND_AND_GOTO',
         'info': {'query': 'red,car', 'label': 'car', 'score': 0.81, 'depth_m': 12.5}},
        {'status': 'SEARCH_FAILED', 'target': 'FIND_AND_GOTO',
         'info': {'query': 'person', 'reason': 'timeout'}},
        {'status': 'TELEMETRY', 'target': 'GOTO_NED_ARRIVED',
         'info': {'x': 10.5, 'y': 5.2}},
    ]
    for evt, msg in zip(test_events, simulate_feedback(test_events)):
        print(f'  evt={evt["status"]:<14} target={evt.get("target",""):<20} → 「{msg}」')


if __name__ == '__main__':
    main()
