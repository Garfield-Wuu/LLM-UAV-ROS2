#!/usr/bin/env python3
"""
UAV LLM Command Translation — Algorithm Validation Experiment
A/B comparison: baseline (direct parse) vs proposed (3-level robust extraction)

Usage:
    python3 run_experiment.py [--host HOST] [--timeout SEC] [--runs N]
"""
import argparse
import csv
import json
import os
import math
import re
import time
import urllib.request
import urllib.error
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

# ── Constants ─────────────────────────────────────────────────────────────────
OLLAMA_HOST = os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/')
TASKS = Path(__file__).resolve().with_name("task_set.json")
MODELS = [
    'qwen3:8b',
    'ministral-3:8b',
    'phi4-mini:3.8b',
    'qwen2.5-coder:7b',
]

ALLOWED_ACTIONS = frozenset({
    'TAKEOFF', 'LAND', 'HOVER', 'MOVE_VELOCITY', 'MOVE_REL',
    'GOTO_NED', 'ORBIT', 'YAW_TO', 'RTL', 'EMERGENCY_STOP', 'SET_SPEED',
    'FIND_AND_GOTO', 'SEARCH',
})

_ACTION_ALIASES: Dict[str, str] = {
    'TAKE_OFF': 'TAKEOFF', 'LIFTOFF': 'TAKEOFF', 'LAUNCH': 'TAKEOFF', 'ASCEND': 'TAKEOFF',
    'LANDING': 'LAND', 'DESCEND': 'LAND', 'SET_DOWN': 'LAND',
    'STOP': 'HOVER', 'WAIT': 'HOVER', 'HOLD': 'HOVER', 'STAY': 'HOVER', 'PAUSE': 'HOVER',
    'MOVE': 'MOVE_REL', 'MOVE_FORWARD': 'MOVE_REL', 'FLY': 'MOVE_REL', 'GO': 'MOVE_REL',
    'GOTO': 'GOTO_NED', 'GO_TO': 'GOTO_NED', 'FLY_TO': 'GOTO_NED', 'NAVIGATE': 'GOTO_NED',
    'NAVIGATE_TO': 'GOTO_NED', 'WAYPOINT': 'GOTO_NED',
    'VELOCITY': 'MOVE_VELOCITY', 'SET_VELOCITY': 'MOVE_VELOCITY', 'MOVE_VEL': 'MOVE_VELOCITY',
    'ROTATE': 'YAW_TO', 'TURN': 'YAW_TO', 'YAW': 'YAW_TO', 'HEADING': 'YAW_TO',
    'RETURN': 'RTL', 'RETURN_HOME': 'RTL', 'GO_HOME': 'RTL', 'HOME': 'RTL',
    'EMERGENCY': 'EMERGENCY_STOP', 'ABORT': 'EMERGENCY_STOP', 'KILL': 'EMERGENCY_STOP',
    'E_STOP': 'EMERGENCY_STOP', 'ESTOP': 'EMERGENCY_STOP',
    'FIND': 'FIND_AND_GOTO', 'LOCATE': 'FIND_AND_GOTO', 'SEEK': 'FIND_AND_GOTO',
    'SCAN': 'SEARCH', 'LOOK': 'SEARCH', 'CHECK': 'SEARCH', 'INVESTIGATE': 'SEARCH',
}

SYSTEM_PROMPT = """\
You are a UAV command translator. Convert the user's natural language flight
instruction into a JSON command for the autopilot.

The available actions are:
  TAKEOFF, LAND, HOVER, MOVE_REL, MOVE_VELOCITY, GOTO_NED, ORBIT, YAW_TO,
  RTL, EMERGENCY_STOP, SET_SPEED, FIND_AND_GOTO, SEARCH

Parameter conventions:
- TAKEOFF.altitude (m, >0.5, default 6.0)
- HOVER.duration (s, optional)
- MOVE_REL.{dx,dy,dz,duration}: dx +forward/-back, dy +right/-left, dz +down/-up
- MOVE_VELOCITY.{vx,vy,vz,yaw_rate,duration}: yaw_rate +CW/-CCW
- GOTO_NED.{x,y,altitude}: x=north, y=east, altitude positive-up
- ORBIT.{cx,cy,radius,speed,duration}
- YAW_TO.angle (deg, absolute heading)
- SET_SPEED.speed (m/s)
- FIND_AND_GOTO.query / SEARCH.query: short label like "person" or "red,car"

Selection hints:
- distance only -> MOVE_REL; speed + time -> MOVE_VELOCITY
- "turn right/left N deg" -> MOVE_VELOCITY with yaw_rate (NOT YAW_TO)
- absolute heading -> YAW_TO
- NED waypoint / explicit x,y -> GOTO_NED
- "fly to/follow + visual target" -> FIND_AND_GOTO
- "look/is there/what" -> SEARCH

Multi-step instructions should be wrapped as {"plan": [...]}.
Single steps should be {"action": "...", "params": {...}}.
For unclear or unsafe inputs, output a HOVER fallback.

UAV state: ARMED, hovering at 6 m altitude, heading 0 deg.
Safety bounds: max altitude 30 m, max speed 3 m/s.
"""


# ── Robust extraction (ported from llm_client.py) ─────────────────────────────

def _strip_fences(text: str) -> str:
    text = re.sub(r'```(?:json)?\s*', '', text)
    text = re.sub(r'<think>.*?</think>', '', text, flags=re.DOTALL)
    return text.strip()


def _balanced_json_candidates(text: str) -> list:
    candidates, depth, start = [], 0, -1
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
    candidates.sort(key=len, reverse=True)
    return candidates


def extract_json_robust(raw: str) -> Optional[Dict[str, Any]]:
    """3-level degraded robust JSON extraction (Algorithm 1 from thesis)."""
    text = _strip_fences(raw)

    # L1: direct parse
    try:
        obj = json.loads(text)
        if isinstance(obj, dict):
            return obj
    except json.JSONDecodeError:
        pass

    # L2: balanced brace candidates (longest first)
    for cand in _balanced_json_candidates(text):
        try:
            obj = json.loads(cand)
            if isinstance(obj, dict) and ('action' in obj or 'plan' in obj):
                return obj
        except json.JSONDecodeError:
            continue

    # L3: regex fallback
    for pat in [
        r'\{[^{}]*"action"\s*:\s*"[^"]+?"[^{}]*\}',
        r'\{\s*"plan"\s*:\s*\[[\s\S]*?\]\s*\}',
    ]:
        m = re.search(pat, text, re.DOTALL)
        if m:
            try:
                obj = json.loads(m.group())
                if isinstance(obj, dict):
                    return obj
            except json.JSONDecodeError:
                continue

    return None


def extract_json_baseline(raw: str) -> Optional[Dict[str, Any]]:
    """Baseline: direct json.loads on raw LLM output (no robust extraction)."""
    try:
        obj = json.loads(raw.strip())
        return obj if isinstance(obj, dict) else None
    except json.JSONDecodeError:
        return None


# ── Schema validation ─────────────────────────────────────────────────────────

def _normalize_action(raw: str) -> str:
    upper = raw.strip().upper()
    return _ACTION_ALIASES.get(upper, upper)


def _extract_actions(obj: Dict[str, Any]) -> List[str]:
    """Return list of canonical action names from a parsed command object."""
    if 'plan' in obj and isinstance(obj['plan'], list):
        if not all(isinstance(step, dict) for step in obj['plan']):
            return []
        return [_normalize_action(str(step.get('action', ''))) for step in obj['plan']]
    return [_normalize_action(str(obj.get('action', '')))]


def schema_valid(obj: Dict[str, Any]) -> bool:
    """Check that all actions are in ALLOWED_ACTIONS."""
    if obj is None:
        return False
    actions = _extract_actions(obj)
    return all(a in ALLOWED_ACTIONS for a in actions) and len(actions) > 0


def primitive_match(obj: Dict[str, Any], expected: List[str]) -> bool:
    """Check that extracted actions exactly match expected primitive sequence."""
    if obj is None:
        return False
    actual = _extract_actions(obj)
    return actual == expected


# ── Ollama inference ──────────────────────────────────────────────────────────

def call_ollama(host: str, model: str, instruction: str, timeout: int = 120) -> Tuple[str, float]:
    """Call Ollama chat API, return (raw_response, elapsed_seconds)."""
    payload = json.dumps({
        'model': model,
        'messages': [
            {'role': 'system', 'content': SYSTEM_PROMPT},
            {'role': 'user',   'content': instruction},
        ],
        'stream': False,
        # NOTE: 'format':'json' is REMOVED to test the robust extraction algorithm.
        # When format:json is enabled, Ollama enforces JSON output at the decoding
        # layer, hiding the value of upstream prompt engineering and downstream
        # extraction. Without it, raw model output is exposed including any
        # markdown fences, <think> blocks, or natural-language preambles.
        # Low temperature reduces sampling variability without fixing the seed.
        'options': {'temperature': 0.1, 'top_p': 0.9},
    }).encode()
    req = urllib.request.Request(
        f'{host}/api/chat',
        data=payload,
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        body = json.loads(resp.read())
    elapsed = time.time() - t0
    return body['message']['content'].strip(), elapsed


# ── Experiment runner ─────────────────────────────────────────────────────────

def run_experiment(host: str, timeout: int, runs: int, out_dir: Path) -> None:
    task_set = json.loads(TASKS.read_text(encoding='utf-8'))
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_path = out_dir / f'summary_{timestamp}.csv'
    raw_dir = out_dir / 'raw'
    raw_dir.mkdir(parents=True, exist_ok=False)

    fieldnames = [
        'model', 'run', 'task_id', 'category', 'instruction',
        'expected',
        'raw_response',
        'baseline_parsed', 'baseline_actions', 'baseline_r_json', 'baseline_r_prim',
        'proposed_parsed', 'proposed_actions', 'proposed_r_json', 'proposed_r_prim',
        'latency_s',
    ]

    all_rows = []

    for model in MODELS:
        print(f'\n{"="*60}')
        print(f'  Model: {model}')
        print(f'{"="*60}')
        model_rows = []

        for run_idx in range(1, runs + 1):
            print(f'\n  Run {run_idx}/{runs}')
            for task in task_set:
                tid = task['id']
                instruction = task['instruction']
                expected = task['expected']

                # ── Inference ────────────────────────────────────────────────
                try:
                    raw, latency = call_ollama(host, model, instruction, timeout)
                except Exception as exc:
                    print(f'    [{tid}] ERROR: {exc}')
                    raw, latency = f'ERROR: {exc}', 0.0

                # ── A: baseline ───────────────────────────────────────────────
                b_obj = extract_json_baseline(raw)
                b_valid = schema_valid(b_obj)
                b_match = primitive_match(b_obj, expected) if b_valid else False
                b_actions = _extract_actions(b_obj) if b_obj else []

                # ── B: proposed ───────────────────────────────────────────────
                p_obj = extract_json_robust(raw)
                p_valid = schema_valid(p_obj)
                p_match = primitive_match(p_obj, expected) if p_valid else False
                p_actions = _extract_actions(p_obj) if p_obj else []

                status = (
                    f'{"✓" if p_valid else "✗"}JSON '
                    f'{"✓" if p_match else "✗"}PRIM'
                )
                print(f'    [{tid}] {status}  {latency:.1f}s  "{instruction[:45]}"')

                row = {
                    'model': model,
                    'run': run_idx,
                    'task_id': tid,
                    'category': task['category'],
                    'instruction': instruction,
                    'expected': json.dumps(expected),
                    'raw_response': raw,
                    'baseline_parsed': json.dumps(b_obj) if b_obj else '',
                    'baseline_actions': json.dumps(b_actions),
                    'baseline_r_json': int(b_valid),
                    'baseline_r_prim': int(b_match),
                    'proposed_parsed': json.dumps(p_obj) if p_obj else '',
                    'proposed_actions': json.dumps(p_actions),
                    'proposed_r_json': int(p_valid),
                    'proposed_r_prim': int(p_match),
                    'latency_s': round(latency, 2),
                }
                model_rows.append(row)
                all_rows.append(row)

        # Save per-model raw JSON
        raw_path = raw_dir / f'{model.replace(":", "_").replace("/", "_")}.json'
        raw_path.write_text(json.dumps(model_rows, ensure_ascii=False, indent=2), encoding='utf-8')
        print(f'\n  Saved raw results → {raw_path}')

    # ── Write CSV ─────────────────────────────────────────────────────────────
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(all_rows)
    print(f'\nCSV saved → {csv_path}')

    # ── Console summary ───────────────────────────────────────────────────────
    print_summary(all_rows, runs)


def print_summary(rows: list, runs: int) -> None:
    print(f'\n{"="*78}')
    print(f'  EXPERIMENT SUMMARY')
    print(f'{"="*78}')
    print(f'  {"Model":<22} {"B_JSON":>7} {"B_PRIM":>7} {"P_JSON":>7} {"P_PRIM":>7} {"ΔJSON":>7} {"AvgLat":>7}')
    print(f'  {"-"*72}')

    models_seen = []
    for r in rows:
        if r['model'] not in models_seen:
            models_seen.append(r['model'])

    for model in models_seen:
        mrows = [r for r in rows if r['model'] == model]
        # Exclude timeouts/errors (latency=0) from latency average
        valid_lat = [r['latency_s'] for r in mrows if r['latency_s'] > 0]
        n = len(mrows)
        b_json  = sum(r['baseline_r_json'] for r in mrows) / n
        b_prim  = sum(r['baseline_r_prim'] for r in mrows) / n
        p_json  = sum(r['proposed_r_json'] for r in mrows) / n
        p_prim  = sum(r['proposed_r_prim'] for r in mrows) / n
        delta   = p_json - b_json
        avg_lat = sum(valid_lat) / len(valid_lat) if valid_lat else 0.0
        print(f'  {model:<22} {b_json:>6.1%} {b_prim:>7.1%} {p_json:>7.1%} {p_prim:>7.1%} {delta:>+6.1%} {avg_lat:>6.2f}s')

    print(f'\n  Per-category breakdown (proposed, R_primitive):')
    cats = sorted(set(r['category'] for r in rows))
    print(f'  {"Category":<16}', end='')
    for m in models_seen:
        print(f'  {m[:12]:>12}', end='')
    print()
    for cat in cats:
        print(f'  {cat:<16}', end='')
        for model in models_seen:
            crow = [r for r in rows if r['model'] == model and r['category'] == cat]
            acc = sum(r['proposed_r_prim'] for r in crow) / len(crow) if crow else 0
            print(f'  {acc:>11.1%} ', end='')
        print()
    print(f'{"="*70}')


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--host',    default=OLLAMA_HOST)
    parser.add_argument('--timeout', type=int,   default=120)
    parser.add_argument('--runs',    type=int,   default=1,
                        help='Repeat runs per model for averaging (default 1)')
    parser.add_argument('--models',  nargs='+',  default=MODELS,
                        help='Override model list')
    args = parser.parse_args()

    if args.runs < 1 or args.timeout < 1:
        parser.error('--runs and --timeout must be positive')
    MODELS[:] = args.models
    out_dir = TASKS.parent / 'runs' / datetime.now().strftime('%Y%m%d_%H%M%S')

    print(f'UAV LLM Algorithm Validation Experiment')
    print(f'  Output:  {out_dir}')
    print(f'  Models:  {MODELS}')
    print(f'  Runs:    {args.runs}')
    print(f'  Tasks:   {len(json.loads(TASKS.read_text(encoding="utf-8")))}')

    run_experiment(args.host, args.timeout, args.runs, out_dir)
