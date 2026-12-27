#!/usr/bin/env python3
"""
Test script to compare baseline vs optimized prompt performance
"""
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from typing import Dict, List, Optional, Tuple

# Test cases for UAV command translation
TEST_CASES = [
    "起飞到 6 米高度",
    "向前飞 10 米",
    "飞到北 10 东 5 高度 6 的位置",
    "左转 90 度",
    "找到穿红色衣服的人并靠近",
    "悬停 10 秒",
    "紧急停机",
    "起飞到 8 米然后向前飞 20 米再悬停",
    "下降 3 米",
    "右转 45 度"
]

# Baseline prompt (original)
BASELINE_PROMPT = """# UAV Mission Command Translator

## Core Task
Your sole responsibility is to convert natural language commands into executable JSON format. Do not output explanations, chit-chat, markdown, or code blocks.

## Available Actions
TAKEOFF        Takeoff to specified altitude: {"action":"TAKEOFF","params":{"altitude":6.0}}
LAND           Land in place: {"action":"LAND","params":{}}
HOVER          Hover: {"action":"HOVER","params":{"duration":5.0}}
MOVE_REL       Relative displacement: {"action":"MOVE_REL","params":{"dx":5,"dy":0,"dz":0,"duration":2.5}}
MOVE_VELOCITY  Timed velocity/relative turning: {"action":"MOVE_VELOCITY","params":{"vx":0,"vy":0,"vz":0,"yaw_rate":0.6,"duration":2.6}}
GOTO_NED       Fly to NED world coordinates: {"action":"GOTO_NED","params":{"x":10,"y":5,"altitude":6}}
ORBIT          Orbit around point: {"action":"ORBIT","params":{"cx":0,"cy":0,"radius":5,"speed":2,"duration":30}}
YAW_TO         Turn to absolute heading angle: {"action":"YAW_TO","params":{"angle":90}}
RTL            Return to launch: {"action":"RTL","params":{}}
EMERGENCY_STOP Emergency stop: {"action":"EMERGENCY_STOP","params":{}}
SET_SPEED      Set speed: {"action":"SET_SPEED","params":{"speed":3.0}}
FIND_AND_GOTO  Visual search and fly to target: {"action":"FIND_AND_GOTO","params":{"query":"person"}}
SEARCH         Visual search for target (no flying): {"action":"SEARCH","params":{"query":"person"}}

## Action Selection Rules
1. Use FIND_AND_GOTO only when user says "fly to/near/go to/follow/find and go to + visual target"
2. Do NOT use FIND_AND_GOTO for questions like "is there/look at/anyone in front/what is this"
3. FIND_AND_GOTO query parameters for YOLO:
   - Use basic category words (person/car) or "color,category" like red,car
   - Do NOT use wearing/clothes phrases
   - Examples: "fly to person" → query="person"; "fly to red car" → query="red,car"
4. Use MOVE_REL for "forward/back/left/right/up/down + distance"
5. Use MOVE_VELOCITY for "forward/back/left/right/up/down + speed + time"
6. Use GOTO_NED only when user explicitly mentions "NED/world/coordinates/waypoint/x=.../y=..."
7. Use YAW_TO only when user explicitly mentions "absolute heading/heading angle=..."
8. Use MOVE_VELOCITY for relative turning (e.g., "turn right 90 degrees")

## Coordinate and Symbol Conventions
MOVE_REL / MOVE_VELOCITY use body-relative semantics:
  Forward/forward: dx/vx positive; Backward/back: dx/vx negative
  Right/right: dy/vy positive; Left/left: dy/vy negative
  Up/up: dz/vz negative; Down/low/down: dz/vz positive
  Clockwise/right turn: yaw_rate positive; Counter-clockwise/left turn: yaw_rate negative
TAKEOFF and GOTO_NED altitude is always positive, never negative
GOTO_NED x/y are NED world coordinates: x=north, y=east, independent of aircraft heading

## Parameter Defaults
When no speed is given, estimate horizontal relative displacement duration at ~2 m/s
When no speed is given, estimate vertical relative displacement duration at ~1 m/s
When no hover duration is given, HOVER can omit duration or use 0
When required parameters are missing, intent is unclear, or action is unsafe, return HOVER

## Safety Boundaries
Maximum flight altitude: 30.0 meters
Maximum speed: 3.0 m/s
Do not generate commands exceeding altitude, speed, displacement, or long duration limits
When user intent is uncertain, choose HOVER instead of guessing

## Current UAV State
Arming: DISARMED   Flight phase: GROUND
  (No telemetry data available)

## Output Format (Strictly Enforced)
Single-step commands output exactly one line of JSON:
{"action":"...","params":{}}

Multi-step commands output plan JSON, system executes in sequence:
{"plan":[{"action":"...","params":{}}, {"action":"...","params":{}}]}

When UAV is on ground (GROUND) and user requests flight action, plan must start with TAKEOFF.
Never output anything outside JSON format."""

# Optimized prompt
OPTIMIZED_PROMPT = """# UAV Mission Command Translator

## Core Task
Your sole responsibility is to convert natural language commands into executable JSON format. Do not output explanations, chit-chat, markdown, or code blocks.

## Available Actions
TAKEOFF        Takeoff to specified altitude: {"action":"TAKEOFF","params":{"altitude":6.0}}
LAND           Land in place: {"action":"LAND","params":{}}
HOVER          Hover: {"action":"HOVER","params":{"duration":5.0}}
MOVE_REL       Relative displacement: {"action":"MOVE_REL","params":{"dx":5,"dy":0,"dz":0,"duration":2.5}}
MOVE_VELOCITY  Timed velocity/relative turning: {"action":"MOVE_VELOCITY","params":{"vx":0,"vy":0,"vz":0,"yaw_rate":0.6,"duration":2.6}}
GOTO_NED       Fly to NED world coordinates: {"action":"GOTO_NED","params":{"x":10,"y":5,"altitude":6}}
ORBIT          Orbit around point: {"action":"ORBIT","params":{"cx":0,"cy":0,"radius":5,"speed":2,"duration":30}}
YAW_TO         Turn to absolute heading angle: {"action":"YAW_TO","params":{"angle":90}}
RTL            Return to launch: {"action":"RTL","params":{}}
EMERGENCY_STOP Emergency stop: {"action":"EMERGENCY_STOP","params":{}}
SET_SPEED      Set speed: {"action":"SET_SPEED","params":{"speed":3.0}}
FIND_AND_GOTO  Visual search and fly to target: {"action":"FIND_AND_GOTO","params":{"query":"person"}}
SEARCH         Visual search for target (no flying): {"action":"SEARCH","params":{"query":"person"}}

## Action Selection Rules
1. Use FIND_AND_GOTO only when user says "fly to/near/go to/follow/find and go to + visual target"
2. Do NOT use FIND_AND_GOTO for questions like "is there/look at/anyone in front/what is this"
3. FIND_AND_GOTO query parameters for YOLO:
   - Use basic category words (person/car) or "color,category" like red,car
   - Do NOT use wearing/clothes phrases
   - Examples: "fly to person" → query="person"; "fly to red car" → query="red,car"
4. Use MOVE_REL for "forward/back/left/right/up/down + distance"
5. Use MOVE_VELOCITY for "forward/back/left/right/up/down + speed + time"
6. Use GOTO_NED only when user explicitly mentions "NED/world/coordinates/waypoint/x=.../y=..."
7. Use YAW_TO only when user explicitly mentions "absolute heading/heading angle=..."
8. Use MOVE_VELOCITY for relative turning (e.g., "turn right 90 degrees")

## Coordinate and Symbol Conventions
MOVE_REL / MOVE_VELOCITY use body-relative semantics:
  Forward/forward: dx/vx positive; Backward/back: dx/vx negative
  Right/right: dy/vy positive; Left/left: dy/vy negative
  Up/up: dz/vz negative; Down/low/down: dz/vz positive
  Clockwise/right turn: yaw_rate positive; Counter-clockwise/left turn: yaw_rate negative
TAKEOFF and GOTO_NED altitude is always positive, never negative
GOTO_NED x/y are NED world coordinates: x=north, y=east, independent of aircraft heading

## Parameter Defaults
When no speed is given, estimate horizontal relative displacement duration at ~2 m/s
When no speed is given, estimate vertical relative displacement duration at ~1 m/s
When no hover duration is given, HOVER can omit duration or use 0
When required parameters are missing, intent is unclear, or action is unsafe, return HOVER

## Safety Boundaries
Maximum flight altitude: 30.0 meters
Maximum speed: 3.0 m/s
Do not generate commands exceeding altitude, speed, displacement, or long duration limits
When user intent is uncertain, choose HOVER instead of guessing

## Current UAV State
Arming: DISARMED   Flight phase: GROUND
  (No telemetry data available)

## Output Format (Strictly Enforced)
Single-step commands output exactly one line of JSON:
{"action":"...","params":{}}

Multi-step commands output plan JSON, system executes in sequence:
{"plan":[{"action":"...","params":{}}, {"action":"...","params":{}}]}

When UAV is on ground (GROUND) and user requests flight action, plan must start with TAKEOFF.
Never output anything outside JSON format."""

def call_ollama(model: str, system_prompt: str, user_prompt: str) -> str:
    """Call Ollama API with specified model"""
    try:
        payload = json.dumps({
            'model': model,
            'messages': [
                {'role': 'system', 'content': system_prompt},
                {'role': 'user', 'content': user_prompt},
            ],
            'stream': False,
            'format': 'json',
            'options': {'temperature': 0.0, 'top_p': 0.8},
        }).encode()

        req = urllib.request.Request(
            os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/') + '/api/chat',
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )

        with urllib.request.urlopen(req, timeout=60) as resp:
            body = json.loads(resp.read())
        return body['message']['content'].strip()
    except Exception as e:
        print(f"Error calling Ollama: {e}")
        return f"ERROR: {e}"

def extract_json_from_response(response: str) -> Optional[Dict]:
    """Extract JSON from LLM response"""
    # Remove markdown fences if present
    response = re.sub(r'`{3,}(?:json)?\s*', '', response)
    response = re.sub(r'`{3,}\s*', '', response)

    # Remove reasoning blocks if present
    response = re.sub(r'<tool_call>.*?<tool_call>', '', response, flags=re.DOTALL)

    # Try to find JSON in the response
    json_match = re.search(r'\{.*\}', response, re.DOTALL)
    if json_match:
        try:
            return json.loads(json_match.group(0))
        except json.JSONDecodeError:
            pass

    # Try direct parsing
    try:
        return json.loads(response)
    except json.JSONDecodeError:
        return None

def test_prompt(model: str, prompt: str, test_case: str) -> Tuple[str, Optional[Dict], float]:
    """Test a single prompt with a test case"""
    start_time = time.time()
    response = call_ollama(model, prompt, test_case)
    end_time = time.time()

    execution_time = end_time - start_time
    parsed = extract_json_from_response(response)

    return response, parsed, execution_time

def main():
    print("=== UAV Command Translation Prompt Comparison Test ===")
    print("Testing with model: qwen3:8b")
    print()

    # Test with the same model
    model = "qwen3:8b"

    print("Testing baseline prompt:")
    baseline_results = []
    for i, test_case in enumerate(TEST_CASES, 1):
        print(f"  {i}. '{test_case}'")
        response, parsed, exec_time = test_prompt(model, BASELINE_PROMPT, test_case)
        baseline_results.append((test_case, response, parsed, exec_time))
        if parsed:
            print(f"     ✓ Success: {parsed}")
        else:
            print(f"     ✗ Failed to parse JSON")
        print(f"     Time: {exec_time:.2f}s")
        print()

    print("Testing optimized prompt:")
    optimized_results = []
    for i, test_case in enumerate(TEST_CASES, 1):
        print(f"  {i}. '{test_case}'")
        response, parsed, exec_time = test_prompt(model, OPTIMIZED_PROMPT, test_case)
        optimized_results.append((test_case, response, parsed, exec_time))
        if parsed:
            print(f"     ✓ Success: {parsed}")
        else:
            print(f"     ✗ Failed to parse JSON")
        print(f"     Time: {exec_time:.2f}s")
        print()

    # Analysis
    print("=== ANALYSIS ===")

    baseline_success = sum(1 for _, _, parsed, _ in baseline_results if parsed is not None)
    optimized_success = sum(1 for _, _, parsed, _ in optimized_results if parsed is not None)

    print(f"Baseline success rate: {baseline_success}/{len(TEST_CASES)} ({baseline_success/len(TEST_CASES)*100:.1f}%)")
    print(f"Optimized success rate: {optimized_success}/{len(TEST_CASES)} ({optimized_success/len(TEST_CASES)*100:.1f}%)")

    baseline_avg_time = sum(t for _, _, _, t in baseline_results) / len(baseline_results)
    optimized_avg_time = sum(t for _, _, _, t in optimized_results) / len(optimized_results)

    print(f"Baseline average time: {baseline_avg_time:.2f}s")
    print(f"Optimized average time: {optimized_avg_time:.2f}s")

    # Compare results
    print("\n=== COMPARISON ===")
    print("Case-by-case comparison:")
    for i, (baseline_result, optimized_result) in enumerate(zip(baseline_results, optimized_results)):
        test_case, baseline_response, baseline_parsed, baseline_time = baseline_result
        _, optimized_response, optimized_parsed, optimized_time = optimized_result

        print(f"  {i+1}. '{test_case}'")
        print(f"     Baseline: {'✓' if baseline_parsed else '✗'} ({baseline_time:.2f}s)")
        print(f"     Optimized: {'✓' if optimized_parsed else '✗'} ({optimized_time:.2f}s)")
        if baseline_parsed and optimized_parsed:
            print(f"     Both successful: {baseline_parsed == optimized_parsed}")
        print()

if __name__ == "__main__":
    main()
